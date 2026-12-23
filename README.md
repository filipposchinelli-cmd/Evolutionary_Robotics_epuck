# Evolutionary_Robotics_epuck
Evolutionary robotics project in C++ for the IRSIM simulator. A simulated e-puck robot solves energy-aware tasks in two ways. First with a hand-designed hybrid architecture (motor schemas, inhibitors, A* planning). Then with neural controllers, a feedforward network and a CTRNN, evolved by a genetic algorithm.
# Same robot, two philosophies: hand-designed vs evolved control for an e-puck

This repository collects a two-part robotics project developed in C++ for the IRSIM simulator. Both parts deal with the same underlying problem: getting an autonomous mobile robot to carry out a useful task without running out of energy. They solve it with two opposite design paradigms.

In **Part I** every decision is written by hand. A simulated e-puck sanitises five rooms of a hospital-like environment, manages its own battery and detergent, and returns to a charging station when needed. Control comes from a motor-schema architecture with explicit inhibitors, extended into a hybrid system with a grid map and A* path planning.

In **Part II** no rule is written at all. A genetic algorithm evolves the weights of a feedforward neural network and of a continuous-time recurrent neural network (CTRNN). The task is to explore towards a goal without draining the battery, and an "explore, recharge, repeat" strategy emerges purely from the shape of the fitness function.

📄 **Full report:** [English](report/IRIN_report_EN.pdf) · [Italiano](report/IRIN_report_IT.pdf)
🖼️ **Visual summary:** [carousel (EN)](carousel/carousel_EN.pdf) · [carosello (IT)](carousel/carousel_IT.pdf)

Authors: **Filippo Schinelli**, course *Introducción a la Robótica Inteligente*, academic year 2025/26.

---

## Part I – A sanitising robot with a hybrid architecture

The robot must find dirty rooms (red light), approach them, clean them with an expanding spiral and mark them as clean (blue light). Throughout the mission it monitors two resources. The battery drains continuously; the detergent is used only while cleaning. When either drops below a threshold, the robot heads to the charging station (yellow light and black floor patch) and stays there until both are full.

<p align="center"><img src="docs/figures/p1_architecture.jpg" width="80%"></p>

Five behaviours (AvoidObstacles, EmergencyRefill, SanitizeRoom, FindDirtyRoom, Wander) are blended by a weighted-sum coordinator. A weighted sum alone was not enough, though. During the spiral, SanitizeRoom must silence obstacle avoidance, because the cleaning ends precisely when the robot touches the wall. At the station, EmergencyRefill must silence everything else, because even a small Wander contribution would make the robot drift off before it is full. A deliberative layer adds a 20 × 20 occupancy grid (15 cm cells), a topological record of each room's state, and A* planning towards the nearest dirty room or the station.

<p align="center"><img src="docs/figures/p1_refill.jpg" width="80%"></p>

The plot above shows a full mission. The battery falls linearly and the detergent in steps during each cleaning. Around t ≈ 690 s both are low, so the robot docks on the black patch, refills, and only then resumes work.

## Part II – Evolving a survival behaviour

The robot has to reach a blue light (the goal) while periodically returning to a yellow light (the charger) at the opposite corner of the arena. Both controllers read 25 inputs: 8 proximity, 8 blue-light, 8 yellow-light and 1 battery sensor. These feed two motor neurons, with no hidden layer.

The **static network** has 52 genes in total, one weight per input plus one bias for each of the two motor neurons. The **CTRNN** adds recurrent connections between the motor neurons, a time constant and a gain per neuron, for 60 genes in total. Its neurons follow τᵢ·dyᵢ/dt = −yᵢ + Σⱼ ωⱼᵢ·σ(yⱼ + θⱼ) + Iᵢ. Because the state decays instead of being recomputed every step, the network keeps a short-term memory of recent stimuli.

The genetic algorithm uses a population of 200, 5 elites, one-point crossover, a 10% mutation rate and 1,000-step evaluations. The per-step fitness is a product of terms:

```
φ = speed · √straightness · √(1 − max proximity) · √forward · (max blue light² + 0.01) · (1 − contact) · √(battery + 0.0001)
F = mean(φ) · (1 − min(collisions, 10) / 10)
```

Because it is a product, any term that hits zero wipes out the step: touching a wall or standing still earns nothing. The square root on the battery is concave, so charging is worth a lot when the battery is nearly empty and little when it is full. This pushes the robot to recharge without camping on the station. The squared blue-light term rewards above all the last stretch towards the goal.

<p align="center">
  <img src="docs/figures/p2_battery_static.jpg" width="49%">
  <img src="docs/figures/p2_battery_ctrnn.jpg" width="49%">
</p>

In the plots, green is the battery and blue is the closeness to the goal. On the left, the **static network** in a simple arena settles into a rigid limit cycle with a period of about 26 steps; its battery never drops below 0.41. On the right, the **CTRNN** in a maze with dead ends shows a more flexible cycle of variable length with multiple top-ups. It does run the battery flat in about 6% of the steps.

| | Static network | CTRNN |
|---|---|---|
| Environment | Simple arena | Curriculum up to a maze |
| Generations | 190 | 908 |
| Best fitness in own environment | 0.376 | 0.423 (intermediate arena), 0.063 in the final maze |
| Fitness on the same complex map | 0.015 | 0.030 |
| Turning vs proximity | Instantaneous, one-to-one | Spread out, anticipatory |

The two peak fitness values are not directly comparable. They come from different arenas and sensor ranges (the CTRNN's yellow-light sensor sees 7 m against 3 m), and each individual was evaluated on a single trial. The only like-for-like comparison is the same-map result, where the recurrent network scores twice as high. The report discusses these limits in detail.

## Repository layout

```
report/                     Full scientific report (EN and IT, PDF)
carousel/                   Visual summary slides (EN and IT, PDF)
part1_hybrid_sanitizer/
  src/                      Controller, experiment and light-object classes (C++)
  params/                   IRSIM parameter files for the two test arenas
  results/                  Sensor and resource plots from three runs, architecture diagram
part2_neuroevolution/
  src/                      Feedforward and CTRNN controllers, experiments, fitness function (C++)
  params/                   Network and GA configuration (iriNeuronSTATIC.txt, iriNeuronCTRNN.txt)
  results/static_nn/        Fitness log, test logs and plots for the static network
  results/ctrnn/            Fitness log, test logs and plots for the CTRNN
docs/
  figures/                  Images used in this README
  original_reports/         The two reports originally submitted for the course
```

The `fitness.log` files have one row per generation, with columns for generation, best fitness and average fitness. The `layerNOutput` and `robotWheels` files are per-step test logs written by IRSIM; the two largest are gzip-compressed.

## Running the code

The sources are not standalone. They plug into the IRSIM simulator used in the course, which is not included here. Following the IRSIM manual, controllers go in `controllers/`, experiments in `experiments/`, the fitness function in `fitnessfunctions/` and parameter files in `paramFiles/`. Part I runs as the student experiment `iri1exp`:

```bash
./irsim -E 30 -p paramFiles/iri1Param_arena1.txt
```

In Part II, the neural experiments are evolved with `-e` and then replayed with the best chromosome via `-c`:

```bash
./irsim -E <experiment number> -p paramFiles/iriNeuronSTATIC.txt -e
```

The experiment numbers depend on how the experiments are registered in your IRSIM `main.cpp`. The evolved best chromosomes were not preserved in the original project folder, so reproducing the controllers requires running the evolution again.

## Notes

This repository and the report were put together after the course from the original code, parameter files and logs. Where the original course reports and the code disagreed, the report follows the code and says so explicitly. The IRSIM simulator and the course materials belong to their respective authors and are not redistributed here.

## References

- Arkin, R. C. (1989). Motor schema-based mobile robot navigation. *The International Journal of Robotics Research*, 8(4), 92–112.
- Beer, R. D. (1995). On the dynamics of small continuous-time recurrent neural networks. *Adaptive Behavior*, 3(4), 469–509.
- Brooks, R. A. (1986). A robust layered control system for a mobile robot. *IEEE Journal of Robotics and Automation*, 2(1), 14–23.
- Floreano, D., and Mondada, F. (1994). Automatic creation of an autonomous agent: Genetic evolution of a neural-network driven robot. *From Animals to Animats 3*, MIT Press, 421–430.
- Hart, P. E., Nilsson, N. J., and Raphael, B. (1968). A formal basis for the heuristic determination of minimum cost paths. *IEEE Transactions on Systems Science and Cybernetics*, 4(2), 100–107.
- Nolfi, S., and Floreano, D. (2000). *Evolutionary Robotics*. MIT Press.
