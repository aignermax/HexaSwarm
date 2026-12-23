# The flying road, explained

This page is for the inventor of the idea: what we built from it, what we found out, and what
could come next. No formulas, and every claim says how sure we are.

## Your idea

Many small flying hexagons click together into a road. A car drives onto it. Behind the car,
the hexagons that are no longer needed let go, fly round to the front and click on again, so
the road keeps growing ahead of the car. It never needs to be longer than the car.

That is a real engineering idea, and we took it seriously. We designed it, calculated it and
simulated it, from a single module up to the full-size car.

## What we built (on the computer)

- **A module you could make.** It is a hexagon of 50 cm with six small propellers in round
  ducts, a battery, a flight computer and six docking connectors at its sides. The parts are
  designed so that an aluminium milling machine and a 3D printer can make them. The design
  files, drawings and parts list are in `engineering/cad/`.
- **The brain of each module.** Every module runs its own program. The modules talk by radio
  and elect one of them as coordinator, which hands out the places in the road. If the
  coordinator breaks, the others elect a new one within a second (*simulated*).
- **A test world.** A physics simulation flies every module from the force of its propellers
  alone, with wind, gusts, radio dropouts and broken parts. Twenty test missions check the
  whole thing, from "one module docks" to "a propeller breaks while the car is on top". All
  twenty pass (*simulated*). Some of them failed first and showed us real problems, which we
  then fixed. That is what the tests are for.
- **A replay viewer.** You can watch the test missions in 3D in a browser (`visualization/`).

## What we found out

**At small scale it works on the computer.** Each module weighs 3.5 kg and can hover for about
11 minutes on one charge (*calculated*). In the simulation, eleven modules carry a 2.5 kg
model car along a platform, and the road rebuilds itself ahead of it (*simulated*).

**A trick made it much better.** At first the road drifted sideways in wind like a raft, because
a level drone can only push up. We tilted each propeller by 10°, alternating left and right.
Now every module can push sideways without tilting, and the road holds its place in a breeze
(*simulated*). The first way we tilted them was wrong. A careful check found the mistake, and
we fixed it before building on it.

**For a real car it does not work with today's batteries.** This is the honest answer, and
it matters most. For a 1 800 kg car the hexagons would have to be big and very many. Even
with unlimited size, they could hover for only about six and a half minutes on today's
batteries (*calculated*). The air blown downwards would be as strong as a hurricane, and the
road would need about 18 megawatts of power (*calculated*). A helicopter or one big drone carries the same
car with far less energy. Batteries about 60 % better than today's would be needed before even
a short trip makes sense.

**Where the idea is strong.** A road made of many small parts keeps working when one part
breaks; we tested that in the simulation. It can change its shape, and it can be carried in
boxes. That makes it interesting for light things: a temporary walkway for a robot, a stage, or
a platform for measuring instruments. It is also a very good research project for teaching
robots to work together, and that is the part we built here.

## What could come next

The next step is real hardware, and it goes slowly and safely (`documentation/roadmap.md`):

1. Test one propeller on a measuring stand, and check whether the calculations are right.
2. Fly one module on a leash.
3. Let two modules dock to each other.
4. Fly seven modules inside a safety net.
5. Only then: the small model car.

Nobody ever stands on or under the platform. And nothing is ordered, built or flown before the
project owner says yes.

## How sure are we?

We use five words in all the documents:

- **calculated** — worked out with formulas;
- **assumed** — a number we picked or took from a data sheet;
- **simulated** — tested in the computer world;
- **measured** — tested on real hardware;
- **validated** — measured and confirmed several times.

Right now everything is *calculated*, *assumed* or *simulated*. Nothing is *measured* yet.
Turning those into *measured* is what the roadmap is for.
