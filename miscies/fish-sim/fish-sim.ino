// Fish Sim | standalone aquarium logic for ESP32-S3, no display driver required.
// Arduino: send f in Serial Monitor (115200 baud) or call tank.feed(x) from loop.
// Display adapter: read tank.fish, tank.food, tank.bubbles and tank.plants after
// tick(). Coordinates are percentages, origin top left. Positive y points down.
// Fish face right if vx > 0. Tail and plant sway range from -1 to 1.
// All rates are illustrative animation choices, not measured animal physiology.
// Desktop check: g++ -std=c++11 -x c++ -DFISH_TEST fish-sim.ino -o check && ./check

// READING GUIDE
// Start at tick() for one moment in the tank, then swim() for one fish.
// To follow a feeding event, trace loop() -> feed() -> tick() -> swim().
// The simulation stores numbers. A screen driver can use them to draw each frame.
// 
// C++ key: int stores whole numbers, float stores decimals (the f in 0.5f),
// and bool stores true or false. A name followed by () calls a function.
// Lines starting with # tell the compiler which code or libraries to include.
#include <stdint.h>
#include <math.h>
#ifdef ARDUINO
#include <Arduino.h>
#endif

// 1. THE TANK AND ITS UNITS
// The namespace groups our names together so other libraries can reuse them.
namespace aquarium {
// constexpr means fixed at compile time. Each step lasts 25 milliseconds,
// so 40 steps make one second. DT is the same interval in seconds.
constexpr unsigned STEP_MS = 25;
constexpr float DT = STEP_MS / 1000.f;
// The bottom 8% of the display is reserved for the tank bed.
constexpr float FLOOR = 92.f;
// These are capacities. Seven fish swim from the start, but food starts empty.
constexpr int N = 7, PELLETS = 24, AIR = 16, STEMS = 9;
// A struct bundles related measurements into one record.
// x and y locate a fish. vx and vy say how quickly each coordinate changes.
// For example, vx = 10 moves the fish 10% of the tank width in one second
// if its velocity stays constant. phase tracks progress through a tail beat.
struct Fish {
  float x, y, vx, vy, phase, tail;
  int target; // -1 while cruising
};
// An active pellet is still in the water. Its age is measured in seconds.
struct Pellet { float x, y, age; bool active; };
struct Bubble { float x, y, radius, rise; };
struct Plant { float x, height, sway; };

// Keep a number between two limits. For example, clip(105, 0, 100) gives 100.
inline float clip(float v, float lo, float hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

// 2. THE SIMULATION ENGINE
// One Tank owns the whole aquarium. Helpers above public: are internal.
class Tank {
  uint32_t seed;
  unsigned remainder = 0;
  float time = 0;
  // Generate a repeatable sequence of values from 0 up to, but excluding, 1.
  // The same seed lets us replay a test with the same starting conditions.
  float random01() {
    seed = 1664525u * seed + 1013904223u;
    return (seed >> 8) / 16777216.f;
  }
  // Choose a horizontal position, radius and rise speed at the supplied depth.
  Bubble bubble(float y) {
    return {5 + 90 * random01(), y, .35f + .8f * random01(), 6 + 10 * random01()};
  }

  // 3. HOW ONE FISH DECIDES WHERE TO SWIM
  // Read the same school snapshot for every swimmer. Only the nearest
  // pellets in sight attract it. Food can be consumed once, even in a crowd.
  Fish swim(int i) {
    // i is the fish number, starting at 0. Work on a copy until the move is ready.
    Fish f = fish[i];
    float dx = 0, dy = 0, avx = 0, avy = 0, sx = 0, sy = 0;
    int neighbours = 0;
    // Look at each other fish j. Skip ourselves. const Fish& lets us read
    // the original neighbour without making another copy or changing it.
    for (int j = 0; j < N; ++j) {
      if (i == j) continue;
      const Fish& other = fish[j];
      float x = other.x - f.x, y = other.y - f.y;
      // Pythagoras gives distance squared. A gap of 3 across and 4 down
      // gives 9 + 16 = 25. Comparing squares saves a square root per pair.
      float d2 = x*x + y*y;
      if (d2 > 28*28) continue;
      ++neighbours;
      dx += x; dy += y;
      avx += other.vx; avy += other.vy;
      // Separation. Inside 8 units, steer away from a crowded neighbour.
      // The +1 keeps the denominator above zero even when positions coincide.
      if (d2 < 64) {
        float repel = (64 - d2) / (d2 + 1);
        sx -= x * repel; sy -= y * repel;
      }
    }
    // Acceleration changes velocity. Two social responses contribute here.
    // Cohesion (0.24) steers towards the average position of nearby fish.
    // Alignment (0.55) nudges velocity towards their average velocity.
    // Skip division when there are no neighbours.
    float ax = 0, ay = 0;
    if (neighbours) {
      ax = .24f * dx/neighbours + .55f * (avx/neighbours - f.vx);
      ay = .24f * dy/neighbours + .55f * (avy/neighbours - f.vy);
    }
    // Find the closest active pellet within 65 units. best holds a squared
    // distance and target holds the pellet's array index. -1 means none.
    float best = 65*65;
    f.target = -1;
    for (int k = 0; k < PELLETS; ++k) {
      if (!food[k].active) continue;
      float x = food[k].x - f.x, y = food[k].y - f.y;
      float d2 = x*x + y*y;
      if (d2 < best) { best = d2; f.target = k; }
    }
    // Within 3 units (3 squared is 9), eat it. Marking it inactive immediately
    // prevents another fish from counting the same meal on this step.
    if (f.target >= 0 && best <= 9) {
      food[f.target].active = false;
      ++eaten;
      f.target = -1;
    }
    if (f.target >= 0) {
      const Pellet& p = food[f.target];
      // Divide the direction vector by distance to give it length 1, then
      // scale it to 23 units per second. The factor 4 controls how quickly
      // the fish adjusts its velocity to follow the sinking pellet.
      float speed = 23 / sqrtf(best);
      ax = 4 * ((p.x - f.x) * speed - f.vx);
      ay = 4 * ((p.y - f.y) * speed - f.vy);
    } else {
      // Without food, keep cruising. i % 4 cycles through 0, 1, 2, 3,
      // giving four cruising speeds. Sine waves add gentle changes in direction.
      float cruise = (f.vx < 0 ? -1.f : 1.f) * (8 + i%4);
      ax += 1.3f * (cruise - f.vx) + 3 * sinf(time*.7f + i);
      ay += 5 * sinf(time*.83f + 2*i) - .85f * f.vy;
    }
    // Turn before the glass. Keep an extra hard bound for extreme inputs.
    // A feeding fish can approach the edge more closely than a cruising fish.
    float margin = f.target < 0 ? 15.f : 5.f;
    ax += 4 * (clip(f.x, margin, 100-margin) - f.x);
    ay += 4 * (clip(f.y, margin, FLOOR-margin) - f.y);
    // Reduce separation while feeding so fish can gather around a pellet.
    float spacing = f.target < 0 ? 1.5f : .34f;
    // Update velocity first, then position. This is semi-implicit Euler.
    // Change in velocity = acceleration times DT. Limit each acceleration
    // component to 65 so a sudden stimulus cannot cause an instant turn.
    f.vx += DT * clip(ax + spacing*sx, -65, 65);
    f.vy += DT * clip(ay + spacing*sy, -65, 65);
    // hypotf combines both velocity components into one speed.
    // Scaling both equally caps speed at 24 while preserving direction.
    float v = hypotf(f.vx, f.vy);
    if (v > 24) { f.vx *= 24/v; f.vy *= 24/v; }
    // Distance travelled = velocity times DT. At 10 units per second,
    // one 0.025-second step moves the fish 0.25 units.
    f.x += DT*f.vx; f.y += DT*f.vy;
    // Reverse the component that crossed the wall and retain 80% of it.
    if (f.x < 4 || f.x > 96) f.vx *= -.8f;
    if (f.y < 3 || f.y > FLOOR-2) f.vy *= -.8f;
    f.x = clip(f.x, 4, 96); f.y = clip(f.y, 3, FLOOR-2);
    // Faster swimming produces faster beats. fmodf wraps the angle after
    // one full cycle (2 pi radians). sinf converts it to a side-to-side swing.
    f.phase = fmodf(f.phase + DT*(5 + .56f*v), 6.2831853f);
    f.tail = sinf(f.phase);
    return f;
  }

 // 4. TANK STATE AND FEEDING
 public:
  // Fixed arrays reserve memory once. The empty braces initialise entries
  // to zero, so every pellet starts inactive. settled counts uneaten pellets.
  Fish fish[N] = {};
  Pellet food[PELLETS] = {};
  Bubble bubbles[AIR] = {};
  Plant plants[STEMS] = {};
  uint32_t eaten = 0, settled = 0;

  // The constructor runs once per new tank. Spread fish across the width
  // and alternate their initial directions. Start bubbles at different depths.
  explicit Tank(uint32_t initialSeed = 42) : seed(initialSeed) {
    for (int i = 0; i < N; ++i)
      fish[i] = {14.f + i*12, 20 + 50*random01(), i%2 ? 8.f : -8.f,
                 0, float(i), sinf(float(i)), -1};
    for (auto& b : bubbles) b = bubble(FLOOR*random01());
    for (int i = 0; i < STEMS; ++i)
      plants[i] = {6.f + 11*i, 10 + 22*random01(), 0};
  }

  // Drop a pinch at x (0..100). Return how many fitted in the fixed pool.
  int feed(float x = 50) {
    // Reject invalid coordinates such as infinity before updating the tank.
    if (!isfinite(x)) return 0;
    int added = 0;
    // auto& means edit each actual pellet. Reuse inactive slots only.
    // Scatter up to five pellets near the surface around the chosen x position.
    for (auto& p : food) {
      if (p.active) continue;
      p = {clip(x + 12*random01()-6, 5, 95), 1 + 3*random01(), 0, true};
      if (++added == 5) break;
    }
    return added;
  }

  // 5. ONE SIMULATION STEP
  // Move the food, update the whole school, then move the bubbles and plants.
  void tick() {
    // Wrap the animation clock periodically to keep small time steps precise.
    time = fmodf(time + DT, 628.31853f);
    for (int k = 0; k < PELLETS; ++k) {
      Pellet& p = food[k];
      if (!p.active) continue;
      p.age += DT;
      // Pellets drift sideways and sink at five different rates. Larger y is
      // deeper. A pellet that reaches the bed leaves the active food supply.
      p.x = clip(p.x + DT*sinf(time + k), 5, 95);
      p.y += DT*(3 + .4f*(k%5));
      if (p.y >= FLOOR) { p.active = false; ++settled; }
    }
    // Keep new positions separate until everyone has moved. This prevents
    // fish at the end of the array from seeing earlier fish one step ahead.
    Fish next[N];
    for (int i = 0; i < N; ++i) next[i] = swim(i);
    for (int i = 0; i < N; ++i) {
      fish[i] = next[i];
      // A later fish may have eaten the pellet this fish was chasing.
      if (fish[i].target >= 0 && !food[fish[i].target].active) fish[i].target = -1;
    }
    // Subtract from y to rise. Reuse a bubble at the bottom when it surfaces.
    for (auto& b : bubbles) {
      b.y -= DT*b.rise;
      b.x = clip(b.x + DT*sinf(time*2 + b.rise), 1, 99);
      if (b.y <= 0) b = bubble(FLOOR);
    }
    // Offset the sway by position so the current appears to travel across plants.
    for (auto& p : plants) p.sway = sinf(time*1.2f + p.x*.08f);
  }

  // Fixed simulation rate, independent of rendering. Discard long pauses.
  void advance(uint32_t elapsedMs) {
    // Example: 60 ms gives two 25 ms steps and saves 10 ms for next time.
    // Cap the incoming time at 250 ms to avoid a long catch-up after a pause.
    remainder += elapsedMs > 250 ? 250 : elapsedMs;
    while (remainder >= STEP_MS) { tick(); remainder -= STEP_MS; }
  }
};
} // namespace aquarium

// 6. ARDUINO INPUT AND OUTPUT
// Only Arduino builds include this section. setup() runs once at startup.
#ifdef ARDUINO
aquarium::Tank tank;
uint32_t lastMs;
void setup() {
  Serial.begin(115200);
  lastMs = millis();
}
// loop() repeats. Sending a lowercase f drops food at x = 50 (the centre).
void loop() {
  if (Serial.available() && Serial.read() == 'f') {
    Serial.print("Added "); Serial.println(tank.feed());
  }
  // millis() reads time since startup. Pass only the elapsed milliseconds
  // to the engine, so a faster loop does not make the fish swim faster.
  uint32_t now = millis();
  tank.advance(now - lastMs);
  lastMs = now;
  // static remembers the last report between calls. Print once per second.
  static uint32_t report = 0;
  if (now - report >= 1000) {
    report = now;
    Serial.print("Fish 0 x,y = "); Serial.print(tank.fish[0].x);
    Serial.print(", "); Serial.print(tank.fish[0].y);
    Serial.print("  Eaten = "); Serial.println(tank.eaten);
  }
  delay(1);
}
#elif defined(FISH_TEST)
// 7. DESKTOP CHECKS
// Compile with FISH_TEST to run these checks. An assert stops the test
// if the condition inside the parentheses is false.
#include <cassert>
#include <cstdio>
int main() {
  using namespace aquarium;
  Tank a, b;
  // Place one pellet just above the bed and check it settles in one step.
  Tank bottom;
  bottom.food[0] = {50, FLOOR-.01f, 0, true};
  bottom.tick();
  assert(bottom.settled == 1 && !bottom.food[0].active);
  // One 100 ms update and ten 10 ms updates should agree on fish 0's x.
  a.advance(100);
  for (int i=0; i<10; ++i) b.advance(10);
  assert(a.fish[0].x == b.fish[0].x);
  Tank t;
  assert(t.feed(NAN)==0);
  unsigned dropped = 0;
  // Six pinches would add 30 pellets. Only 24 slots should be filled.
  for (int i=0; i<6; ++i) dropped += t.feed();
  assert(dropped == PELLETS && t.feed() == 0);
  // 24,000 ticks at 40 ticks per second simulate ten minutes.
  for (int step=0; step<24000; ++step) {
    if (step && step<22000 && step%400==0) dropped += t.feed(step%101);
    t.tick();
    unsigned active = 0;
    for (auto p : t.food) active += p.active;
    // Every dropped pellet must be in exactly one group. This catches
    // disappearing pellets and meals counted twice.
    assert(dropped == active + t.eaten + t.settled);
    for (auto f : t.fish) {
      assert(f.x>=4 && f.x<=96 && f.y>=3 && f.y<=FLOOR-2);
      assert(hypotf(f.vx,f.vy)<=24.001f && fabsf(f.tail)<=1);
      assert(f.target==-1 || (f.target>=0 && f.target<PELLETS && t.food[f.target].active));
    }
    for (auto p : t.plants) assert(fabsf(p.sway)<=1);
    for (auto q : t.bubbles) assert(q.y>0 && q.y<=FLOOR && q.x>=1 && q.x<=99);
  }
  // After feeding stops, allow time for all remaining food to clear.
  assert(t.eaten>0 && t.eaten+t.settled==dropped);
  printf("600 seconds passed. Dropped %u, eaten %u, settled %u. Tank size %zu bytes.\n",
         dropped, unsigned(t.eaten), unsigned(t.settled), sizeof(t));
}
#endif
