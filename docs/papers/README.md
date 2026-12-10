# Related papers and projects

A reading list for taking this SLAM library further. Every link was opened when the entry was added.
**Read first** marks the four to start with.

## How does the front end match a scan, and how could it be faster or more precise?

| | Paper | What to take from it for this repo |
| --- | --- | --- |
| **Read first** | Edwin Olson. *Real-Time Correlative Scan Matching.* ICRA, 2009. [link](https://april.eecs.umich.edu/papers/details.php?name=olson2009icra) | The paper `matcher/csm.rs` follows: the multi-resolution search over a rasterised likelihood field and the covariance taken from the score surface, which is what feeds the pose-graph edges. |
| | Edwin Olson. *M3RSM: Many-to-Many Multi-Resolution Scan Matching.* ICRA, 2015. [link](https://april.eecs.umich.edu/papers/details.php?name=olson2015scanmatch) | A full pyramid of resolutions instead of the two levels used here, built for matching one scan against many candidates, which is the loop-closure verification workload. |
| | Paul J. Besl, Neil D. McKay. *A Method for Registration of 3-D Shapes.* IEEE TPAMI, 1992. [link](https://doi.org/10.1109/34.121791) | The original ICP; read it to see exactly which assumption (nearest sample equals the same physical point) causes the 1.5 cm bias measured in `IcpMatcher`. |
| | Andrea Censi. *An ICP Variant Using a Point-to-Line Metric.* ICRA, 2008. [link](https://doi.org/10.1109/ROBOT.2008.4543181) | The point-to-line refiner that roadmap item 4 asks for, with a closed-form step for the 2D case. |
| | Stefan Kohlbrecher, Oskar von Stryk, Johannes Meyer, Uwe Klingauf. *A Flexible and Scalable SLAM System with Full 3D Motion Estimation.* SSRR, 2011. [link](https://doi.org/10.1109/SSRR.2011.6106777) | Hector SLAM maps with no odometry by aligning each scan to the grid with gradient steps on interpolated cells; it is the closest published system to the no-encoder setting this crate runs in today. |

## How is the back end built, and how are bad loop closures kept out?

| | Paper | What to take from it for this repo |
| --- | --- | --- |
| **Read first** | Giorgio Grisetti, Rainer Kümmerle, Cyrill Stachniss, Wolfram Burgard. *A Tutorial on Graph-Based SLAM.* IEEE Intelligent Transportation Systems Magazine, 2010. [link](http://www2.informatik.uni-freiburg.de/~stachnis/pdf/grisetti10titsmag.pdf) | The derivation behind `graph/`: error functions on poses, linearisation, the sparse normal equations, and why the information matrix of each edge matters. |
| | Feng Lu, Evangelos Milios. *Globally Consistent Range Scan Alignment for Environment Mapping.* Autonomous Robots, 1997. [link](https://doi.org/10.1023/A:1008854305733) | Where the idea of a network of scan-to-scan constraints comes from; useful for seeing which parts of the design are decades old and settled. |
| | Edwin Olson, John Leonard, Seth Teller. *Fast Iterative Alignment of Pose Graphs with Poor Initial Estimates.* ICRA, 2006. [link](https://doi.org/10.1109/ROBOT.2006.1642040) | The source of the Manhattan world benchmark behind the `M3500.g2o` test, and a reminder of how badly a graph can start and still converge. |
| | Kurt Konolige, Giorgio Grisetti, Rainer Kümmerle, Wolfram Burgard, Benson Limketkai, Regis Vincent. *Efficient Sparse Pose Adjustment for 2D Mapping.* IROS, 2010. [link](https://doi.org/10.1109/IROS.2010.5649043) | The optimiser inside Karto and slam_toolbox; shows how to build the sparse system directly so that a re-optimisation stays cheap as keyframes grow. |
| | Rainer Kümmerle, Giorgio Grisetti, Hauke Strasdat, Kurt Konolige, Wolfram Burgard. *g2o: A General Framework for Graph Optimization.* ICRA, 2011. [link](https://doi.org/10.1109/ICRA.2011.5979949) | Defines the file format the M3500 test reads and the solver structure that factrs would be compared against if the graph outgrows rebuild-per-optimise. |
| | Frank Dellaert, Michael Kaess. *Factor Graphs for Robot Perception.* Foundations and Trends in Robotics, 2017. [link](https://www.cs.cmu.edu/~kaess/pub/Dellaert17fnt.pdf) | The reference text for the factor-graph view that factrs implements, including the incremental solving that would replace rebuilding the graph each time. |
| | Pratik Agarwal, Gian Diego Tipaldi, Luciano Spinello, Cyrill Stachniss, Wolfram Burgard. *Robust Map Optimization Using Dynamic Covariance Scaling.* ICRA, 2013. [link](https://doi.org/10.1109/ICRA.2013.6630557) | A robust kernel made for wrong loop closures; compare it with the Huber edge plus chi-squared gate on a cloned graph used in `loop_closure`. |
| | Niko Sünderhauf, Peter Protzel. *Switchable Constraints for Robust Pose Graph SLAM.* IROS, 2012. [link](https://doi.org/10.1109/IROS.2012.6385590) | Lets the optimiser switch a loop edge off instead of gating it beforehand, which removes the need to optimise a clone for every candidate. |
| | Edwin Olson, Pratik Agarwal. *Inference on Networks of Mixtures for Robust Robot Mapping.* RSS, 2012. [link](https://www.roboticsproceedings.org/rss08/p40.html) | Max-mixture edges, a third way to survive false closures, cheap enough to keep every candidate in the graph. |

## How do complete 2D lidar SLAM systems put the pieces together?

| | Paper | What to take from it for this repo |
| --- | --- | --- |
| **Read first** | Wolfgang Hess, Damon Kohler, Holger Rapp, Daniel Andor. *Real-Time Loop Closure in 2D LIDAR SLAM.* ICRA, 2016. [link](https://research.google/pubs/real-time-loop-closure-in-2d-lidar-slam/) | Cartographer: submaps and a branch-and-bound search that makes wide loop-closure windows affordable, which is the planned growth path beyond the fixed 30 m grid. |
| | Steve Macenski, Ivona Jambrecic. *SLAM Toolbox: SLAM for the Dynamic World.* Journal of Open Source Software, 2021. [link](https://joss.theoj.org/papers/10.21105/joss.02783) | The short description of the oracle this crate is measured against, including its lifelong mapping and localisation modes. |
| | Giorgio Grisetti, Cyrill Stachniss, Wolfram Burgard. *Improved Techniques for Grid Mapping with Rao-Blackwellized Particle Filters.* IEEE Transactions on Robotics, 2007. [link](https://doi.org/10.1109/TRO.2006.889486) | GMapping, the particle-filter alternative to a pose graph; worth knowing why the field moved away from it for larger maps. |
| | Cesar Cadena, Luca Carlone, Henry Carrillo, Yasir Latif, Davide Scaramuzza, José Neira, Ian Reid, John J. Leonard. *Past, Present, and Future of Simultaneous Localization and Mapping: Toward the Robust-Perception Age.* IEEE Transactions on Robotics, 2016. [link](https://arxiv.org/abs/1606.05830) | The survey to place this crate in the field and to check which open problems (lifelong maps, failure recovery) the roadmap already names. |
| | Gian Diego Tipaldi, Kai O. Arras. *FLIRT: Interest Regions for 2D Range Data.* ICRA, 2010. [link](https://doi.org/10.1109/ROBOT.2010.5509864) | Descriptors for 2D scans that would let loop-closure candidates be found by appearance and not only by pose distance, which matters once drift exceeds the search radius. |
| | Alberto Elfes. *Using Occupancy Grids for Mobile Robot Perception and Navigation.* IEEE Computer, 1989. [link](https://doi.org/10.1109/2.30720) | The origin of the log-odds grid in `grid/`; read it before changing the hit and miss values. |

## What does motion do to a scan, and how do deskew and odometry fix it?

| | Paper | What to take from it for this repo |
| --- | --- | --- |
| **Read first** | Ignacio Vizzo, Tiziano Guadagnino, Benedikt Mersch, Louis Wiesmann, Jens Behley, Cyrill Stachniss. *KISS-ICP: In Defense of Point-to-Point ICP.* IEEE RA-L, 2023. [link](https://arxiv.org/abs/2209.15397) | Deskew with a constant-velocity model taken from the previous pose estimates, with no IMU; it is the design sketched in roadmap item 1. |
| | Tiziano Guadagnino, Benedikt Mersch, Ignacio Vizzo, Saurabh Gupta, Meher V. R. Malladi, Luca Lobefaro, Guillaume Doisy, Cyrill Stachniss. *Kinematic-ICP: Enhancing LiDAR Odometry with Kinematic Constraints for Wheeled Mobile Robots Moving on Planar Surfaces.* ICRA, 2025. [link](https://arxiv.org/abs/2410.10277) | How to use the fact that a wheeled base cannot slide sideways inside the registration itself, for the planned `process_scan_with_odometry`. |
| | Johann Borenstein, Liqiang Feng. *Measurement and Correction of Systematic Odometry Errors in Mobile Robots.* IEEE Transactions on Robotics and Automation, 1996. [link](https://doi.org/10.1109/70.544770) | The UMBmark square-path test for wheel diameter and track width errors, to run before any odometry prior is trusted. |
| | Andrea Censi, Antonio Franchi, Luca Marchionni, Giuseppe Oriolo. *Simultaneous Calibration of Odometry and Sensor Parameters for Mobile Robots.* IEEE Transactions on Robotics, 2013. [link](https://doi.org/10.1109/TRO.2012.2226380) | Calibrates wheel radii, axle length and the lidar mounting pose together from scan-matching output, so the matcher here can calibrate the car it rides on. |

## How do we know a map is right?

| | Paper | What to take from it for this repo |
| --- | --- | --- |
| | Rainer Kümmerle, Bastian Steder, Christian Dornhege, Michael Ruhnke, Giorgio Grisetti, Cyrill Stachniss, Alexander Kleiner. *On Measuring the Accuracy of SLAM Algorithms.* Autonomous Robots, 2009. [link](http://www2.informatik.uni-freiburg.de/~stachnis/pdf/kuemmerle09auro.pdf) | A metric built on relative displacements between poses, which is the fair way to score the slam_toolbox comparison without a global ground truth. |

## Open-source projects and datasets

| Project | What to read in it |
| --- | --- |
| [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) | The oracle; read its scan matcher parameters and how it deskews through odometry before running the diff. |
| [Cartographer](https://github.com/cartographer-project/cartographer) and its [documentation](https://google-cartographer.readthedocs.io) | The submap, branch-and-bound and gentler sensor-model code referred to in the roadmap. |
| [open_karto](https://github.com/ros-perception/open_karto) | The original Karto mapper and correlative scan matcher that slam_toolbox descends from. |
| [csm](https://github.com/AndreaCensi/csm) | Censi's reference point-to-line ICP, small enough to read in an afternoon. |
| [g2o](https://github.com/RainerKuemmerle/g2o) and [GTSAM](https://github.com/borglab/gtsam) | Reference optimisers to check the M3500 result against and to copy robust-kernel defaults from. |
| [factrs](https://github.com/rpl-cmu/factrs) | The backend this crate wraps; its robust kernels and noise models are the ones to tune. |
| [kiss-icp](https://github.com/PRBonn/kiss-icp) | A compact deskew implementation to port. |
| [evo](https://github.com/MichaelGrupp/evo) | Trajectory error tooling (absolute and relative) for the oracle comparison. |
| [SLAM Benchmarking datasets, University of Freiburg](http://ais.informatik.uni-freiburg.de/slamevaluation/) | Classic 2D lidar logs with the relative-pose references from the Kümmerle metric, ready to become regression fixtures. |

## Where this could go next

- **Deskew, then an odometry prior.** Port the constant-velocity deskew of KISS-ICP into `preprocess`, then add the kinematic constraint of Kinematic-ICP once the car has encoders; calibrate with Borenstein and Feng, and Censi et al.
- **A point-to-line refiner after CSM.** Censi's metric removes the measured point-to-point bias; csm is the reference to test against.
- **Submaps with a branch-and-bound search.** Follow Hess et al. and M3RSM to replace the fixed grid and make wide loop-closure searches cheap.
- **Prove parity with numbers.** Run the Freiburg logs and a house recording through both this crate and slam_toolbox, and score them with the Kümmerle metric and evo; try dynamic covariance scaling against the current chi-squared gate on the same data.
