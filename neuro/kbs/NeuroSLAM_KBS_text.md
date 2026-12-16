      Brain-Inspired 4-DoF Localization-Mapping with
      HippocampalEntorhinal Spatial Representations
                  a,b,∗                   a              a             a                a
Haidong Wang          , Rongbo Yang , Caixia Ning , Yang Gao , Xiangyu Liu

  a School of Articial Intelligence and Robotics, Hunan University of Technology and
                          Business, Changsha, 410205, China
                    b Xiangjiang Laboratory, Changsha, 410205, China




Abstract
Monocular visual-inertial odometry recovers shape but not metric scale, and
drift is removed only where the vehicle recognises mapped ground.                  Neu-
roLocMap is built so that each of those operations stays auditable: a 4-DoF
pose (x, y, z, ψ) in a ten-state EKF whose tenth state holds the log-scale, a
vestibularvisual complementary fusion mirroring the inner ear, and an ex-
plicit experience graph a reader can inspect, with grid-cell and head-direction
populations read out as weighted means. The contribution is structural in-
terpretability rather than a benchmark margin: every state carries a physical
or cognitive meaning, every loop decision is recorded in xed elds and can
be replayed, and every accuracy change in the ablations reported here is at-
tributable to one operator. Accuracy is held comparable, not pursued: the
scale branch carries the metric gain on the towns (Town03 16.07 vs 23.36 m,
Town10HD 14.44 vs 18.61 m), the loop line is worth −0.64 ± 0.58 m over
ve Town10HD repeats and unresolved on Town03 and Town05, and on a
closed-loop benchmark it cuts terminal drift from a mean 765.84±24.57 m to
a median of 6.69 m (mean 15.23 m; range 3.0462.27), lower in all six pairs
(one-sided Wilcoxon p         = 0.016).       On KITTI 09, held out of every sweep,
the untuned gate still res on the one genuine revisit and lowers shape error
by 6.8%. It runs in real time on CPU, and because the map is an explicit
graph rather than a solver artefact, its estimate can be printed and checked
by hand.


  ∗
      Corresponding author.
      Email address: open@hutb.edu.cn (Haidong Wang)



Preprint submitted to Knowledge-Based Systems                          December 10, 2026
Keywords:    Brain-inspired localization-mapping, Vestibular-visual fusion,
Hippocampalentorhinal spatial cells, Grid cells, Visual place recognition,
Cognitive mapping



1. Introduction
   Localization and mapping in three-dimensional environments underpins
autonomous driving,     mobile robotics and intelligent transportation sys-
tems [1].   Practical systems combine cameras, inertial measurement units
and, where available, satellite positioning to obtain a pose estimate, and the
estimate itself is almost always produced by an optimiser or a lter [2], a
choice that carries two costs at once. The map is an artefact of the solver,
so the quantities that produced it, feature tracks and marginal covariances,
carry no spatial meaning that a human or a planner can read, and where
visual features enter the state the per-update cost grows with their number,
which is the customary obstacle to deployment on embedded hardware.
   Biological navigation pays neither cost. Bats localise in three dimensions
by combining visual and vestibular signals with spatially selective cells of
the hippocampal formation [3, 4, 5, 6, 7]. The circuits involved, grid cells,
head-direction cells and place cells, hold position and orientation in a rep-
resentation that is at once metric, low-dimensional and readable as a map.
The appeal of this architecture for robotics is therefore not metaphorical: it
suggests a state whose dimension is xed by the encoding rather than by
scene complexity.
   Transferring the principle to a working system runs into diculties that
compound. Most existing bio-inspired frameworks are planar, whereas road
and indoor deployment requires a three-dimensional representation together
with heading, and their visual front-ends rest on intensity templates whose
discrimination degrades under illumination and viewpoint change, so place
recognition fails exactly where it is most needed, while fusion, where it exists
at all, is either ad hoc or borrowed from tightly coupled optimisation that
reintroduces the feature-dependent cost the biological architecture was meant
to avoid.
   This paper presents NeuroLocMap, a brain-inspired localization-mapping
framework formulated in the 4-DoF pose (x, y, z, ψ): a dual-stream visual
front-end separates appearance from motion (ventral for scene recognition,
dorsal for motion extraction), a vestibular front-end processes inertial data,




                                       2
and the two are combined by a frequency-domain fusion core that instanti-
ates complementary ltering as a xed-dimension (10-state) EKF. Position
is encoded by three-dimensional grid cells, heading by multilayered head-
direction cells, and place by a multilayer experience map that serves as an
episodic memory for recognition and drift correction. The restriction to four
degrees of freedom is deliberate. On road and indoor surfaces the orientation
                                                       ◦
is dominated by yaw, while pitch and roll stay within 5 on three of the ve
routes evaluated here and exceed it on two, the extremes being measured in
Table 7, so a 4-DoF pose captures the motion that matters at a fraction of
the state dimension of a full pose graph [8, 9].   The name is not the Neu-
roSLAM of Yu et al., the three-dimensional grid-cell model that Section 2
treats as the closest predecessor and whose place recognition is learned; what
separates the two is taken up there.
   The contributions follow from that coupling, and they are structural
rather than competitive. The rst is a single 4-DoF pipeline in which dual-
stream visual processing, vestibular modelling and hippocampalentorhinal
spatial representations operate on one state rather than as stacked modules:
an explicit template-creation operator replaces the ve xed templates of Rat-
SLAM and lets the count grow to 929 across the evaluated sequences, and
because such a regime would be unusable at feature-level cost, the fusion core
keeps a xed-dimension ten-state EKF whose gated branches run in a xed
order, so per-update cost is independent of feature count. The second is the
correspondence itself, each module standing for one operation a navigator
performs: perception separates appearance from motion, memory holds an
explicit graph of places, recall proposes a candidate, and revision pulls the
estimate back, which is what lets a reader say where in the human account a
given behaviour belongs. The third is that this correspondence is auditable
rather than asserted. Every state can be printed and set against the map,
every loop decision leaves a record with the same elds, and every change
in accuracy can be traced to one operator: on the towns the scale branch
carries the metric gain (Table 9), the loop line is worth −0.64 ± 0.58 m over
ve Town10HD repeats and is unresolved elsewhere (Table 10), and on the
closed-loop benchmark the same operator cuts terminal displacement from
a mean 765.84 ± 24.57 m to a median of 6.69 m (mean 15.23 m), lower in
all six pairs. A sixth sequence, KITTI 09, was held out of every sweep and
out of the embedding's tuning; there the gate still res on the one genuine
revisit and the shape-only error falls by 6.8%, so the transfer claim rests on
that row rather than on the tuned one.


                                       3
   Structural interpretability is used here in a narrow and checkable sense,
and it asks three things of a system.     Every estimated quantity must be
nameable and tied to a physical or cognitive quantity; every decision must
leave a record with xed elds, so that the decision can be replayed; and every
change in accuracy must be attributable, in an ablation, to one operator.
The claim is that NeuroLocMap meets all three. It is not a claim that its
explanations are easier for a human to use, which this paper does not measure,
nor that its learned parts become transparent; it is a claim about what the
structure makes auditable. Work that explains a learned front-end after the
fact, or explains a robot's action to a user, targets a dierent object, and
Section 2.4 places the three criteria against those lines and against explicit
metric-semantic maps.
   In knowledge-based terms the system carries its knowledge in three au-
ditable forms rather than in a trained black box.     The experience map is
an explicit topological representation whose nodes hold local metric poses
and whose edges hold increments.      The grid-cell and head-direction popu-
lations are a distributed code for position and heading whose readout is a
weighted mean, so the current belief can be printed beside the map and
checked against it. The gate constants and observation models encode prior
knowledge about which sensor is trustworthy in which frequency band, and
because they are held rather than learned that prior stays open to inspec-
tion. Loop closure then takes the shape of retrieval over the rst two forms
followed by consistency-based revision of the retrieved record. The resulting
pose is not itself a driving policy, and we claim no driver or planner benet;
it supports auditable verdicts a decision layer can consume:     whether this
place has been visited, whether the estimate may be anchored to it, and how
far the unobserved drift can have grown. One qualication belongs here: the
retrieval step is an embedding lookup whose coordinates cannot be read, so
the embedding proposes candidates and what stays auditable is the record of
which candidates it proposed, at what similarity, and which gate admitted or
rejected each, together with the graph revision that followed. The knowledge
sits in the map and in the gates, and the embedding is an index into it. The
scale head is held to the same standard. It writes one scalar into the tenth
state, so what it contributes is a number with a stated meaning and a stated
failure signature rather than a hidden correction, and on real imagery it fails
in a direction that the SE(3) and Sim(3) split and Supplementary Section S.1
both expose.




                                      4
2. Related Work
   Three literatures bear on this work: visual-inertial SLAM, which supplies
the tracking core; brain-inspired spatial cognition, which supplies the state
representation; and learning-based visual processing, which supplies much
of the front-end.   Each is summarised below with an explicit statement of
where NeuroLocMap departs from it, and Table 1 collects the architectural
dierences.


2.1. Visual SLAM and Sensor Fusion
   Visual SLAM has developed along two lines. Feature-based systems such
as ORB-SLAM [10] extract sparse keypoints and reach real-time performance
in textured scenes; direct systems such as LSD-SLAM [11] and DSO [12] op-
erate on pixel intensities without feature extraction and recover semi-dense
structure. Place recognition and loop closure have their own tradition, from
the probabilistic bag-of-words model of FAB-MAP [13] to the learned de-
scriptors of NetVLAD [14], with recent work pushing learned descriptors
toward parameter-ecient transfer across seasons and sensors [15], toward
decoupling the semantic content of a descriptor from its appearance so that
pairs align without segmentation at test time [16], and toward adapter mod-
ules that re-t a frozen foundation model to retrieval at a fraction of its
parameter count [17]. Two constraints recur across this literature. Feature-
based pipelines require texture, typically hundreds of keypoints per frame,
and degrade in its absence; direct pipelines require photometric stability and
tolerate neither motion blur nor uncalibrated exposure.    In both cases the
dominant cost is attached to the visual measurements themselves, whether
through extraction and matching or through dense photometric optimisation.
   Fusing an IMU with the camera removes part of that dependence, since
inertial data is unaected by illumination and supplies the high-frequency
motion that vision misses. MSCKF [18] and VINS-Mono [19] exemplify the
tightly coupled formulation, in which feature observations enter the state
and the estimator is solved as one optimisation.    Complementary ltering
takes the opposite view: Mahony et al. [20] and Madgwick et al. [21] divide
the labour by frequency band, letting vision carry the low-frequency estimate
and the IMU the high-frequency dynamics. Tightly coupled estimators reach
high accuracy but require careful bias and scale initialisation and Jacobians
over every feature state; the complementary view yields a smaller, more
transparent core. NeuroLocMap takes the second route and instantiates it



                                      5
as a xed-dimension (10-state) loosely coupled EKF, so that the per-update
cost does not grow with the feature count, while the low/high-frequency
division mirrors the vestibularvisual integration described in the vestibular
literature [22, 23].   Direct and event-based variants push the same fusion
toward higher rates, with a stereo event pipeline that estimates linear velocity
from normal ow and depth [24] and a map-free formulation that recovers
metric-scale velocity under high-speed manoeuvres [25]; both trade the dense
map for temporal bandwidth, whereas NeuroLocMap keeps a frame-based
camera and spends the same budget on the spatial representation instead.
   On the mapping side, Gaussian-splatting systems have recently improved
reconstruction within this journal: ReSemGS-SLAM enforces semantic con-
sistency across views [26], and deblur-aware splatting extends the same rep-
resentation to degraded imagery [27]. Both optimise a photometric map and
neither estimates monocular scale, which places them in a dierent problem
class from the topological map used here; they are cited because they dene
the current state of dense mapping, not because they are direct competitors.


2.2. Brain-Inspired Spatial Cognition
   Biological navigation rests on a small set of spatially selective cell types,
and what makes path integration possible is that the entorhinal circuit sup-
plies the two quantities it needs.    Place cells in the hippocampus re at
specic locations and were the rst evidence of an internal map [28], while
grid cells in the entorhinal cortex carry periodic hexagonal ring elds whose
translation tracks the animal's displacement [4]. Head-direction cells encode
facing as an internal compass [5], speed cells in the same region report run-
ning speed as a linear, context-invariant signal and therefore provide the
velocity that moves the grid pattern [29], and border cells mark the walls
and obstacles that bound reachable space [7]. Moser et al. [30] review how
these populations cooperate, and work on bats established that the same
principles extend to volume, with three-dimensional place and grid cells on
a face-centred cubic lattice and three-dimensional head-direction cells [6].
   Robot implementations of this architecture begin with RatSLAM [8, 31],
which couples continuous attractor networks for pose cells to an experience
map for loop closure and demonstrated suburb-scale operation over 66 km; its
ROS2 re-release extends the same scheme to surface vehicles [32], and a recent
learned variant couples entorhinal-like grid codes with reinforcement learning
for egocentric goal navigation [33]. BatSLAM [34] transferred the scheme to
sonar, and NeuroSLAM [35] extended pose encoding to three dimensions with


                                        6
CNN-based visual processing. Two recent systems are closest to the present
work. ORB-NeuromSLAM couples ORB features with a neuromorphic pro-
cessing chain for three-dimensional mapping [36], and Hybrid-NeuroSLAM
combines visual and inertial cues through neurobiologically inspired modules
at large scale [37]. Both estimate a full 6-DoF pose and therefore carry roll
and pitch in the state; NeuroLocMap commits to 4-DoF instead, which means
roll and pitch are not estimated at all, carried in the lter state only as the
two components a level prior pins, so the observability problems attached to
them do not arise, at the price of the planar-motion assumption discussed in
Section 1.
   The same populations have since been pushed from simulation toward
deployment.   A hierarchical temporal memory replaces the attractor net-
work in NeoSLAM to carry loop closure over long-term operation [38]; a
memristive implementation splits the two-dimensional grid attractor into
one-dimensional X and Y networks to cut die area [39]; and a hippocampal-
formation model driven by a recurrent statespace world model recovers from
the kidnapped-robot problem once the place-cell population is allowed to
switch discretely [40]. What these share with the present work is that the
cell population is the state rather than a feature; what none of them estimates
is metric scale, which is the quantity the loop here revises.
   Knowledge-based systems approach the map from the other direction,
as an explicit body of knowledge rather than a by-product of estimation.
Ontologies supply the concepts and relations that ground sensor symbols in
a domain model, and semantic maps attach those groundings to a metric
topological structure so that a robot can plan over them [41, 42]; qualitative
spatial calculi supply the relations needed to reason about spatial change and
conguration [43]; graph-based semantic atlases carry placeobject relations
into localization and navigation [44].    What these representations share is
that a query can be answered from the map without re-running perception,
which is the property this paper needs from its experience graph.        They
dier in what the nodes denote: the representations above are built around
object, room and task concepts, whereas the nodes here are pose records
created online by the lter and the edges are either sequential increments or
re-anchoring constraints. The graph is therefore a spatial knowledge record
in the same sense, but its nodes are justied geometrically rather than by a
semantic label.
   Three gaps remain in this line.    Most frameworks are planar or encode
position without heading, so they lack the 4-DoF state that road and indoor


                                      7
platforms require; visual front-ends rely on intensity templates whose count
saturates in complex scenes, RatSLAM yielding on the order of ve; and
inertial fusion is either absent or ad hoc, so the frequency-domain comple-
mentarity that biology exploits is not realised in the estimator. The present
system addresses the three in turn: grid cells on a multi-dimensional contin-
uous attractor together with multilayered head-direction cells for the 4-DoF
state, a dual-stream front-end that raises the template count from ve to 929,
and complementary ltering for vestibularvisual fusion.


2.3. Learning-Based Visual Processing
   Deep networks have changed what a visual front-end can supply.           The
dual-stream account of vision, ventral for identity and dorsal for motion, is
well established biologically [45, 46] and has been used to organise recognition
architectures [47, 48]. Transformer models [49] added long-range dependency
modelling through self-attention. The deployment record of these methods
is more mixed than their benchmark record. Place-recognition embeddings
of the kind reviewed above [14, 15] are trained on city-scale coverage and
lose accuracy on unseen domains unless retrained. Cross-domain visual lo-
calization pipelines close part of that gap, but only by adding a dedicated
training stage [50]; a shared retrieval-and-matching backbone over one frozen
foundation model reduces that stage to two ne-tuning passes [51]. Full self-
                                                        2
attention scales quadratically with sequence length, O(N ), which rules out
its use inside a per-frame budget. Learned features also carry no explicit spa-
tial structure, so they cannot be read as a map or tied to metric constraints
without another layer of interpretation.
   NeuroLocMap therefore adopts a narrower contract. Everything learned
is trained in simulation by default and, on the held-out drive, deployed with-
out per-domain retraining; the one embedding ne-tuned on KITTI 07 is
reported as an in-sample bound rather than as a transfer result. The front-
end keeps the ventral/dorsal division and adds a lightweight modulation that
captures globallocal interaction statistically instead of through full attention
matrices. The loop-closure channel uses a learned embedding whose transfer
across domains is measured, not assumed. Template discrimination is then
set by the front-end rather than by a learned metric, which is what lets the
same pipeline run at 3976 FPS on a CPU.




                                       8
2.4. Explainability in Localization and Mapping
   Work on explainability in this area runs along two lines, and neither set-
tles the question this paper asks.   The rst explains a learned component
after the fact: attribution maps over the input, or object-level perturbations
whose eect on the prediction is read as importance, applied to deep visual
odometry [52] and reviewed for vision-based driving [53].     These methods
answer why a network produced an output for a given input, and their evi-
dence is an attribution map whose faithfulness is itself contested. The second
explains a robot to a person: an explainable autonomous robot is dened by
its capacity to answer a user's question about its own action [54], and the
evaluation is correspondingly human-facing. Both lines place a human, or a
human's question, at the centre of the account.
   A separate line makes structure explicit rather than recovering it after-
wards. Metric-semantic SLAM attaches labels to the reconstructed mesh [55],
and layered scene graphs carry places, objects and rooms as named nodes
with typed relations [56], so the map becomes something a downstream mod-
ule can query and the hierarchy states what the map contains. What such
representations do not carry is a record of the estimator's own decisions: the
graph says where the robot believes it is, not why this loop candidate was
accepted and that one rejected, nor which state entry absorbed a given error.
The claim dened in Section 1 is narrower than both lines. It does not ex-
plain a network's output and it does not address a user; it asks whether the
estimator's state and decision record suce for a third party to attribute a
run's error without re-running it, which is what the audit paragraph of Sec-
tion 4 exercises on a single run. The scene-graph systems remain the closest
structural relatives, and the dierence is one of object: they structure the
map, whereas the ten-entry state and the gate record structured here are
what the map is estimated with.


2.5. Comparative Analysis
   Table 1 compares representative bio-inspired frameworks along the di-
mensions that determine what a system can be used for:        degrees of free-
dom, spatial cell types, fusion mechanism, visual processing, loop closure
and temporal modelling. Four dierences recur. Representation is planar in
RatSLAM and BatSLAM, positional without heading in NeuroSLAM, and
fully 6-DoF in the two recent systems; 4-DoF is the middle ground this work
occupies. Visual processing ranges from one-dimensional scanlines to ORB
features, with template diversity as the practical consequence. Fusion ranges


                                      9
                  Table 1: Comparison of bio-inspired navigation frameworks

 Framework            DoF         Spatial Cells    Fusion    Visual Proc.   Loop Closure Temp. Model
 RatSLAM [31]     2D             PC+HDC              Vis.      Scanline         Exp.            -
 BatSLAM [34]     2D             PC+HDC             Sonar       Echo            Exp.            -
 NeuroSLAM [35]   3D              3D-GC              Vis.       CNN             Exp.          LSTM
 ORB-NeuromSLAM 6D            3D-GC+M-HDC            Vis.       ORB             Exp.            -
 Hybrid-NeuroSLAM 6D            GC+HDC            Vis.+IMU       VIO             -              -
 NeuroLocMap 4D 3D-GC+M-HDC Comp. Dual+HART Exp.                                   Trans.
   Abbreviations: PC: Place Cells; HDC: Head Direction Cells; GC: Grid Cells; M-HDC: Multilay-
    ered HDC; Exp.: Experience map; Comp.: Complementary ltering; Trans.: Transformer-inspired
    temporal modelling, meaning a gated recurrence whose gates are held constant together with a
    global-statistics attention term, so the label names the architecture family rather than a trained
    Transformer; Vis.: Visual only; VIO: Visual-inertial odometry; Dual+HART: Dual-stream (ven-
    tral/dorsal) visual processing with HART-inspired spatial attention. A dash marks a quantity the
    source does not report, not a quantity the system lacks. The two rows added after NeuroSLAM
    follow the published descriptions of ORB-NeuromSLAM [36] and Hybrid-NeuroSLAM [37].
    Note  : Our feature enhancement uses global statistical modulation (O(N ) complexity) to approxi-
    mate self-attention eects, rather than full Query-Key-Value operations (O(N 2 )), enabling real-time
    performance without training.


from absent to tightly coupled, with the per-update cost following the choice.
And nothing in the earlier systems couples attention-style feature enhance-
ment to explicit spatial cells. NeuroLocMap addresses each of the four, and
the comparison is architectural: it claims a smaller, more interpretable state,
not accuracy superiority over 6-DoF systems evaluated on other benchmarks.
What separates it on the knowledge side is the separation of the three records.
RatSLAM and NeuroSLAM do hold an experience graph, but it is the only
explicit record in those systems, everything else lying inside the estimator
and readable only as a pose, and their template banks are xed in count,
so the graph is fed by a representation that cannot grow with the environ-
ment. Here the graph, the cell populations and the held gate constants are
three separate objects whose contents can be queried and corrected without
touching the others, and the template set is created rather than xed, so the
record grows with the places actually visited.



3. Method
3.1. Notation and Conventions
   Notation Conventions.
          imu                 f
                                            Superscripts indicate sensory modality ( :
                                                         g             h
                                                                                                      vis

visual,         : inertial,       : fused) or cell type ( : grid cells, : head direction
cells). Subscript t denotes time. Bold uppercase letters denote matrices or




                                                    10
high-dimensional arrays; bold lowercase denotes vectors; calligraphic fonts
denote sets.
   Scale and Deep-Component Symbols. s                    is the global monocular
scale factor relating metric units to VO-relative units, carried as the 10th
                    ∗
EKF state log s; s denotes the ground-truth scale (used in training only).
ẑt is the frozen monocular depth foundation model's (DAv2) metric depth
map, and gθ the lightweight scale-correction head (Section 3.6); et denotes
the learned global scene embedding consumed by the loop-closure line (Sec-
tion 3.8).


3.2. Framework Architecture and Global State-Space Formulation
   Fig. 1 xes the vocabulary used below and shows why the state of Eq. (2)
can stay this small: the two senses disagree in frequency rather than in kind,
and the spatial layers hold the position as activity instead of in a map of
features, so no feature state enters the lter.


3.2.1. Global Discrete State-Space Model
   Every module below reads and writes the same two objects.             A frame
contributes one image and the two inertial readings,


                               Ut = It , a⊤    ⊤
                                                
                                          t , ωt                               (1)


where It is the RGB image that the ventral and dorsal streams of Section 3.3
split between them, and at , ω t are what the labyrinth reports. What survives
to the next frame is a position and a heading,


                        Xt = [xt , yt , zt , ψt ]⊤ ∈ R3 × S 1                  (2)


with   (xt , yt , zt ) in metres and ψt ∈ [−π, π) in radians, kept on the circle
because downstream consumers dierence and average it and because the
head-direction layer of Section 3.7 already represents it as a bump over az-
imuth bins.
   The four panels of Fig. 1 run in the order the rest of the section derives
them.    Vestibular and visual are kept apart because a stream that has to
name the scene degrades a stream that has to measure pixel motion when
the two share one representation. Temporal processing binds them with xed
gates and a fusion whose weights sum to one. Location and mapping keeps
the result, so the spatial layers of Section 3.7 hold it as activity, the lter of




                                         11
                  canals ꞏ otoliths                   canals ꞏ otoliths
                                            canals ꞏ otoliths   canals ꞏ otoliths       thalamo­cortical gate                                    thalamo­cortical       hippocampus ꞏ entorhinal grid
                                                                                                                                                         thalamo­cortical
                                                                                                                                                                  gate
                                                                                                                                                                    thalamo­cortical
                                                                                                                                                                          gate       gate                  hippocampus
                                                                                                                                                                                                  hippocampus         hippocampus
                                                                                                                                                                                                                         ꞏ grid
                                                                                                                                                                                                              ꞏ entorhinal             entorhinal grid
                                                                                                                                                                                                                           entorhinalꞏ grid




                                   Vestibular
              Vestibular SystemVestibular Vestibular
                                           System
                                                System
                                                     System
                                                          Temporal Processing        Temporal
                                                                              Temporal      Temporal
                                                                                             Processing
                                                                                                    Processing
                                                                                                          Processing
                                                                                                       Location    & Mapping
                                                                                                                           Location
                                                                                                                                Location
                                                                                                                                    & Location
                                                                                                                                      Mapping  & Mapping
                                                                                                                                         & Mapping
                                                       LSTM                                        Lightweight
                                                                            LSTMLSTMLSTM Lightweight
                                                                      Lightweight                              Lightweight
                                                                                                         Lightweight
                                                                                                              Lightweight
                                                                                                        Lightweight
                                     rimu            Fixed­Gate
                                                       r_imu
                                                         rimur_imu   rimu Fixed
                                                                    Attention
                                                               rimur_imu           Gate
                                                                                Fixed
                                                                                ­- Gate
                                                                              Module      GateAttention
                                                                                       ­- Gate
                                                                                      Fixed     GateAttention
                                                                                                     Attention
                                                                                              ­-Attention
                                                                                                Gate      Module
                                                                                                           Attention
                                                                                                          Attention
                                                                                                        Module  Module
                                                                                                              Module Module
                                                                                                                    Module
                                                                                                                        Global Branch
                                                                         0               0                          0
                                                                                                                        GAP → MLP →
                                                                                                                                 0   0       0     0                0



                                                                                                                          (Sigmoid )

                                            vimu                                vimuv_imu
                                                                              v_imu   vimuv_imu
                                                                                            vimu         Input Ft
                                                                                                                        Local Branch
                                                                                                                                                       Output F′t

                                                                                                                         1×1 Conv →
                                                                                                                          (Softmax )
                                                                                    0                                        0           0               0




                                                                                                                           Features
                                                                                                                           Temporal
                                                                                                                          Features
                                                                                             Temporal ↓ Features Temporal
                                                                                                                      Temporal   Features
                                                                                                                                        Features
                                                                                                                                       Features
                                                                                                                                 Features
                                                                               Complementary
                                                              Complementary Fusion    Complementary
                                                                                             Fusion
                                                                                  Complementary      Fusion
                                                                                                 Fusion
                  Visual Cortex         Visual  Cortex
                                                  Visual
                                              Visual      Cortex
                                                     Cortex
                                         HART               HARTHARTHART
                                      dual­stream                  dual-stream
                                                              dual-stream
                                                         dual-stream
                                                              dual­stream
                                                                   dual­stream
                                                         dual­stream

 MonocularTown                      MonocularTown
                              MonocularTown
                         MonocularTown
                         MonocularTown
                              MonocularTown
                                    MonocularTown                                   Hippocampal Spatial
                                                                                                   Hippocampal
                                                                                                        Cells Hippocampal
                                                                                                         Hippocampal  Spatial
                                                                                                                  Spatial Cells
                                                                                                                        node:   CellsCells
                                                                                                                             Spatial
                                                                                                                               metric pose node: metric
                                                                                                                                                      node:posemetric
                                                                                                                                                                 node:
                                                                                                                                                                   inside
                                                                                                                                                                      pose   inside
                                                                                                                                                                         metric pose inside
 RGB                     RGB RGB RGB                                                                                    link: pose incrementlink: poselink:
                                                                                                                                                         increment
                                                                                                                                                            poselink:
                                                                                                                                                                   increment
                                                                                                                                                                     on
                                                                                                                                                                      poseit increment
                                                                                                                                                                               on it    on it

        Dorsal stream              Dorsal
                              Dorsal stream
                                     stream
                               Ventral   Dorsal
                                           stream
                                           stream
                                        stream   stream
                                                stream
                                                     Ventral stream
                                                          Ventral
                                                                Ventral
                                                             stream     stream
                                                                   stream
                                                                   stream
                                                                        stream          +                                            + + +
                                                                                                                        loop edge: drift­relaxed
                                                                                                                                             loop edge:
                                                                                                                                                      loop  edge:loop
                                                                                                                                                                    drift­relaxed
                                                                                                                                                          drift­relaxededge: drift­relaxed

          (motion)                    (motion)
                                (motion)
                                (appearance)(motion) (appearance)
                                                           (appearance)
                                                     (appearance)(appearance)
                                                                 (appearance)
                                                           (appearance)
   V1        MT    MST      V1   V2    V4      IT                HD ψ, x, y, z                          HD ψ, x, y, zHD ψ,4­DoF
                                                                                               3D grid cell               x, y, zHD ψ,pose3Dz grid cell 3D grid cell 3D grid cell
                                                                                                                                       x, y,                                  4­DoFexperience
                                                                                                                                                                              4-DoF      4­DoF pose 4-DoF
                                                                                                                                                                                    pose 4-DoF              map
                                                                                                                                                                                                    4­DoF pose     experience map map map
                                                                                                                                                                                                                       experience
                                                                                                                                                                                                                            experience




Figure 1: The framework drawn as the four stages it computes, in the order they run,
and every symbol is the one used in Sections 3.43.8. Vestibular: the canal branch takes
the yaw rate rimu and the otolith branch the gravity-compensated integrals, so this panel
supplies the high-frequency band that vision lacks.                                                                     Visual cortex: one MonocularTown
frame becomes the 12×16 map, and HART splits it into the dorsal (V 1 ⇒ M T ⇒ M ST ) and
ventral (V 1 ⇒ V 2 ⇒ V 4 ⇒ IT ) streams, so place recognition and ego-motion never compete
for one descriptor. Temporal processing: the two streams are concatenated and ltered
by the xed gates i0 = 0.55, f0 = 0.60, o0 = 0.92, which are constants rather than trained
weights, then fused with the inertial band so that HLP + HHP = 1 at the 0.707 crossover,
where the cuto sits at ωc = 10 rad/s, and written into the 36 × 36 head-direction ring and
         3
the 36       grid-cell cube whose bump centre is the 4-DoF pose. Location and mapping: the
decoded poses draw the trajectory with its experience nodes (purple), joined by sequential
links that carry the pose increment (blue) and closed by the drift-relaxed loop-closure
edges (red). Every number in the gure is a released constant. The four panels are also
the four operations on which the interpretability claim rests  perceive, hold, retrieve,
pull back  so the correspondence the paper argues for is legible in the gure itself.




Section 3.5.3 fuses it, and the experience map of Section 3.8 re-anchors it at
veried revisits.
Two corrections sit above this chain and act on the fused estimate rather
than on the raw streams. A monocular scale recovery branch (Section 3.6)
drives the scale state from a train-once head over a frozen depth model, and
a learned-embedding loop-closure line (Section 3.8) re-anchors the trajectory
at veried revisits; both are trained in simulation and frozen at deployment,
with the single exception of the embedding head ne-tuned on KITTI 07 for
the in-sample row (Section 4), unlike the baseline's kinematic scale observ-



                                                                                        12
ability, which plateaus at the VO-relative scale and never reaches an absolute
one.


3.3. Visual Cortex: Ventral and Dorsal Pathways
   The front-end follows the primate split between a ventral, or what,
stream and a dorsal, or where, stream, because the descriptor that place
recognition needs and the pixel motion that ego-motion needs interfere when
a single representation has to serve both.
   From retina to the map.             Only the last two stages of the hierarchy
produce quantities the pipeline consumes, so the early ones are specied in
                                                               H×W ×3
one sentence. The retinalLGN stage converts the frame It ∈ R         to lu-
minance, applies contrast-limited adaptive histogram equalisation (CLAHE,
clip limit λ = 0.02 over a 4 × 4 tile grid) and smooths with a Gaussian kernel
Kσ at σ = 0.5 pixels; centresurround antagonism comes for free, without a
tunable parameter. The V1V4 stage normalises the dynamic range, down-
samples to a 12 × 16 map Zt and removes the map mean, which discards
global illumination osets while preserving layout, the discrete counterpart
of divisive normalisation. One substitution is worth recording because the
released code diers from the proled reference here: the shipped MATLAB
template path replaces the CLAHE call by a xed contrast stretch over the
same tile grid, a code-generation constraint rather than a modelling choice,
so a reader re-running the bundle sees the stretch and a reader reproducing
Table 12 sees the equaliser.
   The representation the map layer sees is the vectorised map

                               ϕt = vec(Zt ) ∈ R192 ,                        (3)

whose dimension is xed by the map size, analogous to the view-selective,
position-invariant representations of IT cortex.
   Template matching.           Place recognition relies on template matching
with cosine similarity, which is more robust than intensity metrics such as
sum-of-absolute-dierences (SAD):

                                                   ϕ⊤t ϕi
                        dcos (ϕt , ϕi ) = 1 −                                (4)
                                                 ∥ϕt ∥ ∥ϕi ∥
A new visual template (VT) is created when the current scene is suciently
dierent from all existing templates:

                               min dcos (ϕt , ϕi ) > τvt ,                   (5)
                           i∈VT


                                          13
with τvt = 0.08, set below the OpenRatSLAM default so that similar streets
remain distinguishable and shared by every sequence; the value is listed with
the other constants in Section 4.         Template count therefore adapts to how
repetitive a route is, which is the mechanism behind the 5-to-929 range mea-
sured later.
   Two streams.      Following the dual-stream theory of biological vision [45,
46], the two channels read the same V1 output. The oriented-gradient chan-
nel carries spatial structure and feeds the V1→V4 stage; the ventral channel
carries texture and contrast and stands for V4→IT:


                     Fgrad
                      t    = w∥ ∥∇Zt ∥ + wz Zt ,                                     (6)
                     ventral
                   Ft          = wv Zt + wt σlocal (Zt ) + wc Cλ (Zt ),              (7)


where σlocal is the local standard deviation and Cλ the contrast operator of
the retinal stage. In the rst channel the gradient magnitude plays the role of
orientation-selective simple-cell responses and the weighted sum aggregates
them into a compact layout map; the second channel weights appearance, tex-
ture and contrast in that order, mimicking V4 selectivity and IT invariance.
The weights are (w∥ , wz ) = (0.6, 0.4) and (wv , wt , wc ) = (0.4, 0.3, 0.3), each
set xed and shared by every scene, and no scene-specic tuning is applied;
                                                       ◦
the four orientations that feed ∥∇Zt ∥ are spaced at 45 with a Gabor wave-
length of 4 pixels, which xes the remaining free width in the stage at λ/π .
The two channels are combined by a global-statistics attention that weights
each by its scene-level contrast, the cheap stand-in for querykeyvalue that
keeps the stage at O(N ), and that attention scales the normalised feature by
1 + 0.5â with â the scene-level gain. The module is called HART in Fig. 1
and in Table 1, and the name labels the architectural family rather than a
trained network: what runs is the global-statistics attention just described,
which carries no learned weight and no querykeyvalue product.
   Fixed-coecient gates.             The temporal module is a gated recurrence
whose three gates are constants held for every sequence, taken once from the
vestibularvisual integration literature [22, 23]; no gate transformation and
no input matrix is learned, so the two streams are joined by


       xt = Fgrad ; Fventral
                            
             t       t        ,         Ct = f0 Ct−1 + i0 xt ,        ht = o0 Ct ,   (8)


with i0 = 0.55, f0 = 0.60 and o0 = 0.92. Because the input enters through the
scalar gain i0 rather than a matrix and the gates do not read the state, Eq. (8)
is a rst-order innite-impulse-response lter with pole f0 , the degenerate


                                             14
member of the LSTM family, and the gate vocabulary is kept only to make
that correspondence explicit. The values carry the behavioural claim without
further prose: a forget gate near one half gives the short-term retention of
hippocampal replay, an output gate near unity keeps the response led by
current self-motion in the vestibular manner, and the balanced input gate
trades novelty against stability.
   Nothing here is tted, which is what makes the module deployable on
arrival: every environment carries its own visual statistics and representative
training data are impractical to collect, whereas the constants are held, so
all ve evaluation sequences that xed the constants, four simulated and one
real, run without environment-specic tuning, and a sixth real sequence runs
on the same constants without any of them moving. The same xedness keeps
it cheap, with no backpropagation and no gradient computation, 3976 FPS
on CPU in the reference implementation, and constant gates that map onto
FPGAs and neuromorphic hardware without weight storage or update logic.
Section 4 compares this lter against NeuroSLAM's learned LSTM under one
protocol; the claim is not that constants beat learning in general but that a
task whose structure matches the biological mechanism can be served by a
principled constant-coecient design that needs no training.
   Visual Motion Extraction.        In addition to scene recognition, the visual
front-end extracts ego-motion cues from inter-frame correspondences, mim-
icking dorsal-stream processing in area MST. The division of labour follows
the primate hierarchy rather than a generic feature extractor: MT carries
local motion in small receptive elds and MST pools those signals into a
wide-eld pattern that reports the observer's own displacement, so this pa-
per never asks the motion branch to recognise a place and never asks the
appearance branch to estimate velocity. Under the 4-DoF planar constraint
that pooled pattern reduces to two quantities, the yaw increment and the
direction of translation, and both are exactly what the state of Eq. (12)
consumes; the magnitude is left to the scale state, because optic ow alone
cannot x metric size.
   Sparse Correspondences and Relative Pose.                  Each frame con-
tributes N ORB keypoints with rotated-BRIEF descriptors. Matches pass a
mutual nearest-neighbour test with the Lowe ratio and are lifted to bearing
vectors with the inverse intrinsic matrix. The essential matrix follows from
a RANSAC-wrapped minimal solver on the epipolar constraint and is de-
composed into the inter-frame rotation and a unit translation direction. The
yaw increment comes from the ZYX decomposition of that rotation with a


                                      15
gimbal-lock guard. Robustness is enforced twice, at the descriptor level for
uniqueness and then at the geometric level for consensus, and the consensus
set doubles as the degeneracy test used below.
   Scale Ambiguity and Observation Injection.                 The decomposed
translation is unit-norm: it xes direction and never magnitude. The metric
                                               vis
displacement over one interval is therefore ∆pt = st t̂t , where st = exp(x10,t )
is the tenth state of Eq. (12) (Section 3.6); one symbol s denotes this quan-
tity throughout. Below a minimum inlier count the frame is not admitted
as a motion measurement, and the zero-displacement placeholder enters the
lter with inated noise, acting as a no-motion prior. Otherwise the inlier
count ninl yields a quality factor qf   = clip(n0 /ninl , 1/3, 3) that multiplies
the observation covariance together with a smooth residual factor, clamped
to [0.008, 10] (Section 3.5.3).
   Beyond this motion stream, the front-end also supplies the pixel-level
metric depth eld ẑt and the learned scene embeddings et used by the two
higher-level corrections.   The motion pathway never consumes depth, and
both are inferred asynchronously and cached outside the real-time path.


3.4. Vestibular System
   The vestibular front-end processes inertial measurements to extract self-
motion cues analogous to the mammalian vestibular system. The vestibular
apparatus comprises semicircular canals (angular velocity) and otolith organs
(linear acceleration). The three canals sit roughly orthogonal, so a rotation
about any axis excites a specic combination of them, and the horizontal
canal, whose plane stays close to the ground in a walking or driving posture,
carries nearly all of the yaw signal used here; over the band above one or
two hertz its aerents report angular velocity faithfully, which is the phys-
iological reason the gyroscope channel occupies the high-frequency branch
of Section 3.5.   The otoliths respond to the vector sum of linear accelera-
tion and gravity, so a sustained tilt and a steady acceleration produce the
same aerent pattern, and telling them apart needs a gravity estimate that
these organs alone cannot supply; that ambiguity is why the implementation
keeps the accelerometer as a high-frequency speed channel and maintains no
gravity-vector state, an omission whose cost is measured in Section 4.6.
   Angular Velocity Extraction.          The gyroscope enters through its raw
z -axis channel, after one constant bias estimated from the static start-up
window and subtracted thereafter (Section 3.5); no per-frame bias estimation




                                        16
is performed. Under the planar constraint the yaw rate is

                                    g
                           rt ≈ e⊤
                                 z ωt ,    ez = (0, 0, 1)⊤ ,                     (9)


so the state receives only the azimuthal component of the gyroscope vector
and the other two axes are discarded outright, which is the horizontal-canal
cue of the paragraph above. Roll and pitch are carried in the state and over-
written to zero by the ungated update of row U after every visual correction,
so the two axes are integrated and then discarded rather than never inte-
grated, and what the lter reports is a heading with the other two angles at
zero, which makes the 4-DoF label literal rather than approximate.
   Linear Acceleration Usage.          For a planar 4-DoF state only two inertial
quantities matter beyond yaw: an along-track speed and a vertical speed.
The reference implementation derives indicative versions of both by removing
the gravity magnitude g from the measured specic force and integrating over
the frame interval ∆t with constant gains κt and κz ,

                                                                  
                  v̂t = κt ∥at ∥ − g ∆t,        v̂z,t = κz at,z − g ∆t,         (10)


where at is the accelerometer reading and g the gravitational acceleration.
The construction is crude by design: it carries no bias state and no gravity-
vector estimate, because its only role is to give the reference implementation
a high-frequency channel.       The deployed lter takes the same band from
the IMU propagation of Section 3.5.3. The consequences of treating g as a
constant are examined as a failure mode in Section 4.6.
   Bias Estimation.         The accelerometer and gyroscope biases that enter
the kinematic cues are estimated once, in the static start-up window of each
sequence (the rst 200 samples with the platform at rest), and are then held
constant; no online gravity-vector estimation is performed and a constant
gravity magnitude is used for specic-force compensation.             This keeps the
front-end free of extra lter states and is sucient at the 20 Hz CARLA
cadence (KITTI 07 is processed at its native ≈9.6 Hz,             ∆t ≈ 0.104 s); the
residual eect of a xed gravity magnitude is analyzed as a failure mode in
the discussion.


3.5. VestibularVisual Fusion: Frequency-Domain Principle and Deployed
     Filter
   The framework is a one-way chain. Each camera frame yields a relative
displacement, a yaw increment and an inlier count, which the lter propagates


                                           17
across the inter-frame interval with (13)(14) before any correction is applied;
the gated branches of Table 3 then run in the order velocity, attitude, scale
and position, because each supplies a quantity that a later branch measures
against. The heading branch is implemented but disabled in every reported
run, leaving four active branches, and the ltered pose then drives the spatial
layer, never the reverse (Sections 3.73.8).
   The frequency split gives each modality the band in which it is reliable,
visual odometry for slow motion and inertial integration for transients, so nei-
ther is treated as an absolute observation of comparable condence and the
lter needs no arbitration between them. The state stays at ten dimensions,
so the cost per update does not grow with the number of tracked features
and any branch can be disabled without perturbing the others; no down-
stream stage feeds back, which is what makes the ablation of Section 4.3
readable as independent switches.       Each group of Fig. 1 inherits one bio-
logical arrangement, and that inheritance xes what it may output: canals
and otoliths for a high-frequency, drift-prone channel and nothing more; the
dorsalventral split, so that recognition and ego-motion never compete for
one descriptor; a gated recurrence standing in for the thalamo-cortical hold;
and the entorhinalhippocampal pair, which is why the ltered state stays
at ten dimensions while the map lives outside it as discrete nodes. Where
the biology oers a quantity this paper does not need, it is dropped outright;
Section 3.7 names the populations absorbed into the four groups.


3.5.1. Biological Principle and Frequency-Domain Complementarity
   Filter Design.   Let Lτ denote a low-pass lter with time constant τ , and
Hτ the complementary high-pass lter satisfying Lτ + Hτ = Id, with Id the
identity operator. Realized recursively,

                   Lt = αiir Lt−1 + (1 − αiir )xt ,   L0 = 0                (11)

where αiir is the IIR forgetting factor and Lt the low-frequency smoothed
signal.
   Biological Analogy.      The recursion is the discrete counterpart of mul-
tisensory integration in the vestibular nuclei and posterior parietal cortex
(area 7a), where neurons carry weighted combinations of visual and vestib-
ular tuning proles.   The analogy stops at the weights.       Those neurons re-
weight the two inputs according to their momentary reliability, whereas the
coecients here are constants, because judging reliability requires an inde-
pendent reference that could declare one channel wrong, and the deployment


                                        18
    (a) Frequency Domain                           (b) Time Domain                 (c) Biological Analogy

                                                                                       Visual System        Vestibular System
                                         2.5
                                                                                          V1→MT/MST            VNuclei → PIVC T

                                             2.0                                       Low-pass                      High-pass




                            Velocity (m/s)
                                             1.5                                                 CNS Integration
                                                                                          (Vestibular Nuclei + Cerebellum)
                                             1                                                   vf = HLP · vvis + HHP · vimu
                                                                                                             Optimal estimate

                                             0.5                                             Robust Self­Motion
                                                                                                 Estimate
                                             0 0                                            ( ✓ Drift-free ✓ Fast response)
                                                       2   4      6       8   10
                                                               Time (s)


Figure 2:   Frequency-domain principle of the vestibularvisual fusion.                                     (a) Frequency-
domain analysis of the complementary low- and high-pass characteristics,                                                with the
crossover marked at
              √     ωc = 10 rad/s, where both branches fall to a normalised magni-
tude of R = 1/ 2 ≈ 0.707. (b) Time-domain signal comparison. (c) Biological analogy to
vestibularvisual integration in the CNS. (a)(c) illustrate the principle of Section 3.5.1;
the deployed lter that produces all reported results is specied in Section 3.5.3.




has none. The judgement is carried instead by the chi-square test on each
innovation (Section 3.5.3), which asks only whether an observation disagrees
with the state it is meant to correct.
    Discrete-Time Implementation.                                     With sampling interval ∆t we imple-
ment rst-order IIR lters and set the forgetting factors from the target time
constants, αiir = exp(−∆t/τ ) and αr,iir = exp(−∆t/τr ), so that the analogue
cut-o is reproduced at the 20 Hz cadence used here.
    Frequency-Domain Transfer Functions.                                           The pair is complementary
by construction, HLP (slap ) + HHP (slap ) = 1 at every frequency, so the cut-o
ωc = 1/τ is the only free parameter in the split and it alone decides which
channel carries which band. With τ = 0.1 s the cut-o lands at ωc = 10 rad/s
(≈ 1.6 Hz), between the band where vestibular aerents report angular veloc-
ity faithfully (above 12 Hz, Section 3.4) and the band where visual motion
perception dominates (below 0.5 Hz [22]), so the handover is placed where
both channels remain trustworthy.                               The placement is not neutral in either
direction: a longer τ would admit integrated IMU error into the slow band,
where no observation bounds it, and a shorter one would push visual jitter
into the fast band, where no second cue is available to smooth it.                                                          Fig. 2
shows the same split in three views, the transfer pair crossing at ωc (a), the
two signals it separates in time (b), and the nucleiparietal arrangement the
recursion stands in for (c).



                                                                19
3.5.2. Temporal Alignment
   Both sensors are driven by a single cadence in the synchronous CARLA
setting (20 Hz,   ∆t = 0.05 s), and a lightweight aligner pairs each camera
frame with the nearest IMU sample within a 0.02 s tolerance by greedy one-
to-one matching, so no IMU sample is consumed twice.                   Timestamps were
checked frame by frame over all 5000 CARLA frames and the 1101 KITTI 07
frames, with no gaps and no dropped frames, so the fusion operates on pre-
aligned samples and requires no intra-frame interpolation.


3.5.3. Deployed Implementation: Total-State EKF with Error-State Covari-
       ance
   State.    The deployed fusion core is a total-state EKF whose covariance
is propagated in error-state form, with state

                                                                 ⊤
                     xt = x, y, z, vx , vy , vz , ϕ, θ, ψ, log st                 (12)


i.e. position, velocity, Euler attitude and a tenth state log st , the online scale
that links the VO frame to the metric world (notation of Section 3.1; the
scale branch is detailed in Section 3.6). The tenth state is what makes the
other nine interpretable in metres: without it the visual channel would only
be consistent up to scale. Ten entries are carried, six of which are estimated
(planar position, planar velocity, heading and the log-scale) and four held by
construction (z , vz , roll and pitch).
   Table 2 states, for each entry, what the quantity means, what drives it,
and how a reader can check it against something outside the lter. The table
is the operational form of the interpretability claim rather than an illustration
of it: a state whose meaning, driver and failure signature cannot be put in
this form is not carried in the state.
   Prediction.     Between observations the state is propagated by IMU kine-
matics,


                    aw                                     gw = [0, 0, −g]⊤ ,
                                       
                     t = R(Θt ) at − ba + gw ,
                                                       
                   Θt+1 = wrap Θt + (ω t − bg )∆t ,
                    y                                                             (13)
             x
                          = vtx , vty + aw,x    w,y           z
                                                  
            vt+1 , vt+1                  t   , at    ∆t,     vt+1 = 0,
             x      y         x y        x y
                                             
            pt+1 , pt+1 = pt , pt + vt , vt ∆t,          zt+1 = zt ,

with R(·) the body-to-world rotation, wrap(·) mapping an angle to (−π, π],
g constant, and ba , bg xed from the static start (Section 3.4). The form is

                                           20
Table 2: The ten state entries, six estimated and four clamped: meaning, unit, driver, and
the check a reader can run. Row U of Table 3 pins roll, pitch and altitude; that clamp is
why the attitude columns carry a stated failure mode on sustained grades rather than an
estimate.

Symbol Quantity              Unit     Driven by             Read-out and failure signature

(x, y)   position            m        IMU prediction;       plotted over the graph; a wrong
                                      VO position           value leaves the mapped corridor
z        altitude            m        propagated;           inert by design, never estimated,
                                      clamped to z0         no claim rests on it
                                 −1
(vx , vy ) planar velocity   ms       IMU acceleration;     must match the VO increment; a
                                      VO velocity           persistent oset marks a scale
                                                            error
                                 −1
vz       vertical velocity m s        clamped to zero       xed by the planar motion model
(ϕ, θ)   roll, pitch         rad      pinned level by       exceeded on a sustained grade;
                                      row U                 cost measured in Table 7
ψ        heading             rad      gyroscope; VO         compared with the head-direction
                                      heading               population read-out
log s    VO scale                    depth-scale branch;   exp(log s) converts VO units to
                                      kinematic fallback    metres; drift here leaves the shape
                                                            right and the length wrong




deliberate: the vertical channel is frozen, with the vertical velocity clamped
to zero after every prediction and the altitude held at its initial value, so
the lter propagates exactly the planar 4-DoF motion model assumed in
Section 3.2, and that clamp is what keeps the planar VO increments and
the tenth scale state mutually consistent. Integration is explicit in the cur-
                        1
rent velocity with no
                        2
                          a∆t2 term, so the position Jacobian contains only
∂px /∂v x = ∂py /∂v y = ∆t and the attitude block of F is the identity, which
keeps the Jacobian sparse and cheap to form. The heading is propagated with
the gyroscope alone, roll and pitch being pinned level by the ungated update
of row U rather than integrated, which is the same freeze as the vertical
channel applied to the two attitude components. The covariance follows


                                   Pt+1 = Ft Pt F⊤
                                                 t + Qc ∆t,                                  (14)


with process noise and initial covariance xed once for all sequences,


                 Qc = diag 0.18, 0.18, 0.09, 0.72, 0.72, 0.36,
                                                                 
                                   7.2e−3, 7.2e−3, 1.8e−2, 2.0e−5 ,                          (15)
                                                                             
                 P0 = diag 2, 2, 0.5, 2, 2, 1, 0.05, 0.05, 0.05, 0.64 ,

                                                  21
                                                                2 −1  2 −3
ordered as (p, v, Θ, log s): the entries of Qc carry the units m s , m s ,
    2 −1      −1
rad s and s (the tenth state is log s, dimensionless, so its noise density
                                              2    2 −2    2
is per second), and those of P0 the units m , m s , rad and 1; the scale
variance 0.64 corresponds to the σ0      = 0.8 log prior, and log s starts at 0
(unit scale). A pure-IMU dead-reckoning copy is maintained in parallel for
diagnostic purposes; it is not a comparison row in the experiments, but the
drift it accumulates over a full route is reported in Section 4 as the measured
cost of the frozen channel.
   The vertical entries of Qc and P0 are non-zero because the prediction
mixes axes through the rotation that maps body acceleration into the world
frame, and a zero vertical variance would contradict a non-zero horizontal
one. What holds altitude and attitude in place is a single ungated update
that runs after every visual correction instead of through a gate, observing
(z, ϕ, θ) against (initz , 0, 0) with R = diag(25, 0.01, 0.01): the altitude row
deliberately weak, the two attitude rows deliberately strong, and Table 3
carries it as row U for that reason.      Its attitude gain is 0.83 on the rst
update and settles near 0.2 at the deployed cadence (0.6 at a thirty-frame
cadence), so roll and pitch reach level within a few frames.      The altitude
row is inert in the reported runs, because its prior is the same initz the
clamp restores and its residual is therefore zero at every update, but it still
                                          2                2
compresses Pzz to a xed point of 0.34 m at 20 Hz (1.9 m at a thirty-frame
                                                      2             2
cadence), an order below the guard ceilings of 25 m and 10 (m/s) . Those
ceilings matter only if the clamp is lifted, and a 6-DoF lter would have to
redesign this block rather than delete one line. The vertical magnitudes are
the horizontal ones attenuated rather than separately tuned:       0.09 against
0.18 and 0.36 against 0.72 in Qc , 1 against 2 in the initial velocity variance,
0.5 against 2 in altitude.
   Gated Observation Update.   ⊤
                                         Each branch produces an innovation
y = z − h(x̂) with S = HPH + Robs , accepted only if

                              y⊤ S−1 y < χ2 (d; αχ ).                      (16)


   The branches, their models and the deployed thresholds are listed in Ta-
ble 3 and applied in the order of the table, for the dependency reason given
above.  Branch 1, disabled in the deployed runs, would recover yaw from
                                                                   2
turn kinematics: on frames with mean speed > 3 m/s, |a⊥ | > 0.3 m/s and
|ωz | < 1.2 rad/s, the ratio a⊥ /|v| is integrated onto a heading base indepen-
dent of both the gyroscope and the current heading estimate, giving a yaw



                                        22
                                                         ◦
observation with a per-frame step limit of 0.26 rad (≈ 15 ). Branch 4 is a
dual-path, log-domain scale observation: the calibrated depth scale of Sec-
tion 3.6 takes precedence and is frozen inside a 0.30 dead band in the log
domain (≈ 1.35×; used for all reported runs and set as the released-code de-
fault), while the kinematic cue |a⊥ |/(|ω|v) is used whenever the depth path is
unavailable, skipped or gated out. Each active branch carries its own obser-
vation model, gate threshold and residual window, and no branch observes a
quantity from the same signal it later corrects, which is why the four active
gates are tested separately within one frame rather than jointly. One gate
departs from the dimension of its residual, deliberately: branch 2 carries a
scalar innovation but is tested against the two-degree-of-freedom threshold,
                                           √
which widens its acceptance region by          2 in standardised residual and ad-
mits frames a stricter test would reject. It is left that way because all ve
thresholds were swept as one family before any ablation run, so retuning one
would move the operating point at which every reported table was measured,
and the over-acceptance is bounded by the residual itself, since Robs = 0.20
together with the quality factor ρ sets the covariance inside S.
   Quality-Adaptive Noise.
                1
                                      The VO inlier count ninl gives qf =
clip(60/ninl , 3 , 3), and a smooth residual factor comes from the mean
of that branch's last 10 Mahalanobis distances, ρ = clip qf [ 0.05 +
                         
(d/5dof )1.5 ], 0.008, 10 ; the nominal covariance of Table 3 is multiplied by
ρ. Degraded frames thus contribute less and degenerate frames contribute
nothing beyond an inated no-motion prior.
   Numerical Stability and Ablation Integrity.                  All updates use
the Joseph form with post-update regularisation (symmetrisation plus a
minimum-eigenvalue clamp), so the covariance stays positive denite over
the 5000-frame CARLA runs (1101 frames on KITTI 07) without reinitial-
isation.   Because each branch is an independent gated term, disabling one
leaves the others' formulations untouched; the single coupling runs through
the tenth state, which the scale-branch ablation isolates by construction.
This is what makes the ablation matrix of Section 4.3 interpretable.


3.5.4. Reference Implementation:      Fixed-Weight Combination (Ablation
       Only)
   The MATLAB reference implementation realizes the principle of Sec-
tion 3.5.1 directly, as a xed-weight convex combination with binary activity
gating: η = 0.3 for translation, ηr = 0.7 for yaw and 0.5 for height, with the
fallback cue taken from the gravity-compensated specic-force magnitude



                                      23
Table 3: Observation branches of the 10-state fusion core. Branches 25 are applied in
this order and are those used in all reported runs, followed by the ungated level prior of
row U; branch 1 is implemented but disabled in that conguration (see the table note).

#      Observation z (dim)                  h(x̂)            χ2 (d; αχ )               Robs
 †
                   R
1      yaw from        a⊥ /|v| dt (turn       ψ             3.84 (1;0.95)              0.05
       frames), (1)
2      VO displacement over ∆teff ,          ∥v∥            9.21 (2;0.99)              0.20
       scaled by s, on heading, (1)
3      level prior on (ϕ, θ): zero          (ϕ, θ)          9.21 (2;0.99)         diag(0.05, 0.50)
       attitude, (2)
4      log-scale: depth median or           log s           6.63 (1;0.99)    0.05 (depth) / 0.02 (kin.)
       |a⊥ |/(|ω|v), (1)
5      re-anchored VO increment             (x, y)         13.82 (2;0.999)        diag(0.06, 0.06)
       ×s, 30 frames, (2)
U      (z, ϕ, θ) against (initz , 0, 0),   (z, ϕ, θ)            none            diag(25, 0.01, 0.01)
       (3)

∆teff denotes the measured inter-frame interval actually spanned by the VO increment,
                                                       †
         not a nominal frame period. Branch 1              is implemented and documented for
      completeness, but its ag is o in the conguration that produced every reported
    number, so the deployed lter runs branches 25 only; it is listed because the released
code contains it, not because it contributes to the results. Branch 5's height prior is the
     altitude row of row U, and row U is not a gate: it runs untested after every visual
update and holds roll, pitch and altitude in place (Section 3.5.3). Each Robs is scaled by
     the quality factor of Section 3.5.3; thresholds and covariances were xed before the
                       ablation runs and are identical across the ve sequences.




when the visual channel is inactive. The weights and clamps were xed once
and kept identical across all sequences. This component is the xed-weight
reference of the ablation and the object of the runtime measurements, not
the source of the main results; its per-update cost is O(1) with two scalar
states per fused channel, which makes it the lightest element of the pipeline.


3.6. Monocular Scale Recovery Branch
      Problem.The tenth state log s is driven by two cues: turn kinematics,
observable only in turning frames (294/1101 frames on KITTI 07) and, by
construction, recovering only the VO-relative scale, and, in the deployed con-
guration, the calibrated depth path of this section, which takes precedence
whenever it is available (Section 3.5.3). Neither cue determines the absolute
scale between the visual frame and the metric world on its own. Monocular
metric-depth networks oer an independent cue, but their zero-shot predic-


                                                     24
tions carry a scene-dependent bias (a preliminary study showed the raw depth
scale to be unreliable across scenes), so raw depth cannot serve directly as a
scale observation. The depth estimates are used only through their statistics:
a lightweight calibration maps those features to the true global scale, trained
once on simulation and frozen at deployment.
    Operation.     The branch runs per inter-frame interval, not per IMU step.
For each interval the frozen depth model emits one metric depth map; eight
depth statistics are formed from it and median-smoothed over W =50 inter-
vals; the head returns a single log-scale prediction, and a sliding median of
those predictions is compared with the lter state.                 Only outside the 0.30
dead band of Section 3.5.3 does the result enter branch 4 of Table 3. The
head is therefore never a pose estimator: it contributes one scalar at a small
fraction of the frame rate, cannot move the trajectory by itself, and is by-
passed whenever it is unavailable or its innovation is gated out.
    Structure.     For each frame t, let ẑt denote the metric depth map pre-
dicted by a frozen monocular depth foundation model (Depth-Anything-V2,
outdoor head). We summarize it into an 8-dimensional feature vector

                                                            p10      p90
             ft = log ŝtdav2 , log dmed , log(dstd
                 
                                     t          t +ϵ), log dt , log dt ,
                                             ⊤
                   log(ŝtinl +1), fx /W, 1 ,                                          (17)

where    ŝtdav2 is the windowed-median zero-shot depth scale estimate (VO
displacement over      median    metric     depth    over     the   inter-frame   interval);
 med p10 p90 std
d   ,d   , d , d are the metric-depth median, percentiles, and standard
deviation;  ŝtinl is the feature-inlier-consistent scale; and fx /W encodes the
camera geometry.         A windowed median (W =50 intervals) smooths each
feature. The scale head gθ is a compact MLP 8→64→64→1 (ReLU, ∼4.8k
parameters) that predicts the log scale

                                ℓ̂t = gθ (ft ) ≈ log s∗t ,                             (18)

supervised, during training only, by the per-interval ground-truth scale

                                           ∥p∗t − p∗t−1 ∥
                               ℓ∗t = log                  ,                            (19)
                                           ∥pt − pt−1 ∥
       ∗
where p are ground-truth metric positions (available in simulation) and p
the VO positions.
    Train-Once Protocol.The head is optimized on three simulated towns
                                          −3                 −3
(Town05/03/07) with Adam (learning rate 10 , weight decay 10 ), MSE


                                            25
loss on standardized features, and early stopping on a held-out split (10%);
the feature standardization is frozen together with the weights.      A fourth
town (Town10HD) is held out entirely, and no real-world data is seen. After
training, all parameters are frozen. There is no per-sequence calibration and
no online adaptation at deployment, and the head is used as-is on every test
sequence.
   Gated Integration.       The prediction ŝt   = exp(gθ (ft )) enters the EKF
as the scale-branch observation in the log domain, where it takes over the
initialization of log s from the depth median as soon as the branch activates
and then pulls the scale state through a chi-square-gated update with a
log-domain dead band, suppressing the kinematic scale observation for as
long as it stays active so that the two sources of scale evidence never ght.
The correction is scale-only by design, adjusting the 10th state and through
it the visual-velocity observations while never rewriting position or attitude
directly, so a wrong scale prediction degrades gracefully instead of corrupting
the fused trajectory.
   Zero-Shot Behavior and Honest Limits.             Within the simulation do-
main the learned mapping generalizes across scenes, including the held-out
town, and outperforms an ordinary-least-squares calibration baseline on all
ve evaluation sequences. Across the sim-to-real boundary, however, the map-
ping does not transfer. On KITTI 07 the head predicts a scale correction in
the wrong direction (s ≈ 0.3 where the route requires ≈ 1.8), and deploying
it degrades the EKF (Supplementary Section S.1 quanties this failure). All
real-world results in this paper therefore run without the scale branch, a lim-
itation we return to in the experiments. The head's computational cost is
negligible:   ∼4.8k parameters and sub-millisecond CPU inference per frame,
outside the real-time critical path. The frozen depth backbone is evaluated
asynchronously and cached.


3.7. Entorhinal Cortex: Grid Cells and Head Direction Cells
                                          3
    Two layers carry the metric pose: a 36 grid-cell population for (x, y, z)
and a 36 × 36 head-direction population for ψ . The 3D structure follows
the bat entorhinal recordings of [6] and the periodic rodent grids of [4], but
the layer is specied here by the operators it applies rather than by a eld
equation, because the deployed code iterates it frame by frame and every
property this paper relies on, a single packet, a bounded integer shift and a
readout that is a weighted mean, belongs to the discrete update rather than
to its continuum limit.


                                      26
   Three further populations are absorbed rather than instantiated. Place
cells re at discrete locations, whereas the position here is the centre of
mass of the grid-cell packet, so a distributed code carries what a place cell
would carry in punctate form and the discrete place memory passes to the
experience map of Section 3.8. Speed cells report running speed rather than
                                                                          f
location, and the quantity that shifts the packet is the fused estimate vt of
Section 3.5, so that role sits in the front-end. Border cells are left out on
purpose: the routes are outdoors, where no wall stays in view long enough to
serve as a geometric reference, and drift is corrected by the experience map
instead.
   The frame update.                   g         N ×N ×N
                              ∈ R≥0x y z be the activity of the grid-cell
                             Let A
layer, Nx = Ny = Nz = 36, and ⟨·⟩N index arithmetic modulo N . A frame
applies ve operations in a xed order, drawn as that order in Fig. 3(c);
the order is forced, since projecting rst would discard the surround the
inhibition exists to remove, and the shift follows the projection because it
relocates a packet whose mass has already been xed.
   The release also contains one pathway that no reported run arms: a re-
seen template can add energy at the cell where it was created, through a gain
that decays with the number of re-matches and vanishes beyond d0 ≈ 2.83.
Neither pipeline writes template energy back into the spatial layer, so the
term is identically zero on every frame of every sequence and is omitted from
the update below; its form is recorded in Supplementary Section S.6.
   The two circular convolutions follow, both kernels unit-sum so that con-
volution conserves mass,

                         O                                      O
              Kexc =              kσexc (ui ),        Kinh =             kσinh (ui ),
                        i=x,y,z                                i=x,y,z                  (20)

             kσ (u) = N (u; 0, σ),               |u| ≤ rσ ,

evaluated at σexc = 1.5 on rexc = 3 and σinh = 2 on rinh = 2, so the excitation
              3                       3
footprint is 7 and the inhibition 5 . The released code does not factor
the kernel: it walks the lattice once and, at every cell that holds activity,
adds the kernel into that cell's neighbourhood, so the cost follows the size of
the active set rather than the number of lattice sites. The inhibition reads
the excited eld rather than the input, which keeps the two kernels from
cancelling pointwise,


                Ãt = Kexc ⊛ Agt−1 ,               A′t = Ãt − Kinh ⊛ Ãt ,             (21)



                                                 27
so the carried packet is spread by the excitation before the inhibition sees it.
A projection then removes the background and restores unit mass,


                          [A − θ]+
         Pθ (A) =                    ,             [·]+ = max(0, ·),   θg = 2 × 10−4 ,   (22)
                        ∥[A − θ]+ ∥1

which is the only step that removes activity, both kernels conserving it. The
shift closes the frame,


                                 Agt = Π vtf ∆t Pθg A′t ,
                                                      
                                                                                         (23)


where Π interpolates rather than rounds: the plane is turned by the integer
quarter-turns of the yaw increment and the remainder is distributed bilinearly
over the four neighbouring cells, the vertical displacement being split the
same way between its oor and ceiling bins. The layer therefore never leaves
the torus while still carrying sub-cell position, which is what lets the readout
                                g
resolve below the bin size. A0 is a single cell at the starting pose, so every
later state inherits its unit mass from the projection rather than from the
initialisation.
                                      3                       3
   The asymmetry of the kernel pair, 7 at σexc = 1.5 against 5 at σinh = 2
with θg between the two, is what leaves a single packet: a narrower excitation
lets the packet split, a wider one lets it spread until the threshold deletes it.
This is not proved in continuous time, which is where the formulation parts
from the continuous attractor models; it is checked on every frame that the
packet stays single and that Eq. (23) keeps its mass at one.
   Head direction.     The head-direction layer applies the same pair of op-
                                h    N ×Nh                                 ◦
erators on a dierent lattice, A ∈ R ψ      with Nψ = Nh = 36 and a 10
azimuth bin,

                                          
     Aht = Pθh        Π(∆ψt ) Kh ⊛ Aht−1               ∆ψt = ⌊γψ rf ∆t⌋, ⌊γh vzf ∆t⌋ ,
                                                                                    
                                               ,                                         (24)


with θh = θg and the gains of Table 4. Height is a nominal axis here: the
                                                                         ψ
deployed lter freezes the vertical channel, so the second component of ∆t
is zero in the reported runs while the layer still represents altitude for a
consumer that needs it.




                                                     28
(a) activity packet Atg
                                                            (c) one frame of the attractor
                                          slice at ẑt


                                                                                                    fused kinematics vft, ωtf
y




                                                                                                 shift by ⌊γ v fΔt⌋ cells, x, y, z

                                  x
 g           3
At ∈ ℝ 36 of unit mass; its centre is

                                                                                                 excite g, inhibit [ ⋅ − θg] + ,
                 g               g
pt̂ = ∑ ci, j, kAi, j, k/ ∑ Ai, j, k
     i, j, k             i, j, k
so the place code needs no separate population                                                     renormalise to ‖A g‖1 = 1
(b) kernel  on a torus       g




                                                                                         one bump Atg, shifted but single; here a
                                                                                   matched template would inject E0(30 − e 1.2dm )/30




                                                                             readout pt̂ from the bump, ψt̂ from the head-direction layer
one cell's 7 × 7 footprint, σ = 1.5; indices wrap

a, b, c =                   (u; 0, σ)
  g
                  ∏
             u ∈ {a, b, c}

excite 73, inhibit 53 (σ = 2)                               that pathway is never armed in the released configuration,
                                                            so drift is corrected by the experience map
their width ratio holds one bump




Figure 3: The grid-cell layer drawn as the quantities it computes. (a) A horizontal slice at
ẑt through the 363 population: path integration keeps a single packet of unit mass, and the
centre of mass of that packet is the position readout, so no separate place-cell population
is needed.                        (b) The excitation kernel of one cell, 7 × 7 × 7 with σ                                              = 1.5 cells per axis,
applied as a direct stencil around the cells that carry energy, drawn on the torus where
the neighbours of index 0 are the cells at index 35; the wider 5 × 5 × 5 inhibition (σ = 2)
is the second half of the same update. (c) One frame in the order it is executed: the fused
kinematics supply the sub-cell shift, excitation and inhibition with L1 renormalisation
leave a single bump, and the bump is decoded into p̂t and ψ̂t . The injection of a matched
template is drawn where it would act; the released conguration never arms that pathway,
so drift is corrected by the experience map of Section 3.8.



Table 4: Path-integration gains and cell sizes of the spatial layers (values from the released
implementation; the height channels are nominal because the deployed lter freezes the
vertical channel).

                    Axis                                 Gain                                                 Cell size              Toroidal period

                    Grid x, y                            γx = γy = 1 cell/m                                   1 m                    36 m
                    Grid z                               γz = 36/(2π) ≈ 5.73 cells/m                          ≈ 0.17 m               ≈ 6.3 m
                    HD azimuth                           γψ = 36/(2π) ≈ 5.73 bins/rad                         10◦                    360◦
                    HD height                            γh = 36/(2π) ≈ 5.73 layers/m                         ≈ 0.17 m               ≈ 6.3 m




                                                                                          29
   Pose Readout.                The metric pose is decoded from the cell activities by
centre-of-mass (population-vector) decoding:

                                 P               g
                                  i,j,k ci,j,k Ai,j,k,t
       p̂t = (x̂t , ŷt , ẑt ) = P           g         ,     ci,j,k = (xi , yj , zk )          (25)
                                      i,j,k Ai,j,k,t
                                                                      !
                         X                         X
       ψ̂t = atan2              Ahu,h,t sin θu ,         Ahu,h,t cos θu ,     θu = 2πu/Nψ       (26)
                          u,h                      u,h


The readout is well posed only because Eq. (23) leaves one packet of unit
mass on the torus: the rst moment is then a single position rather than an
average over a multimodal eld, and it resolves below the bin size because the
packet spans several cells. Yaw comes from the rst circular moments, which
stay continuous across the 0/2π seam where a linear average would break.
The inverse map I takes a pose and returns a unit-mass bump centred on
it; it is used only for re-anchoring, and its existence is what lets the readout
remain a weighted mean rather than a learned decoder.
   What the layers encode, and what moves the error.                                        The two
layers integrate the ltered pose into a bump of activity, are read out and
never written back, so they are not a second estimator; decoding the bump
gates novelty and denes the loop constraints, but it never corrects the l-
ter, and no claim is made that attractor dynamics earn accuracy on their
own.    What they give the pose is a form: position is the rst moment of
a normalised packet and heading a circular moment, so the estimate can
be printed, compared against the map and re-anchored without a decoder,
which is the property the knowledge-based reading of Section 1 rests on. The
ablations that disable them remove that form and with it the node-transition
signal the experience map consumes, so the degradation those rows report is
the price of losing the interface rather than a measurement of attractor accu-
racy. What moves the numbers in Table 11 is the scale state and the loop line,
both downstream of the lter, and Section 4.3 separates their contributions
from the interface they attach to.


3.8. Hippocampal Experience Map and Loop Closure
   In the brain the hippocampus links place representations into episodic
memories, and replay of those memories supports navigation.                              The experi-
ence map is the engineering counterpart: a graph whose nodes are spatial
experiences, so that topology carries loop closure while the metric pose inside



                                                         30
each node keeps local accuracy. Its purpose here is narrow, to hold the drift
correction that the lter cannot observe.
   Experience Representation.              Each experience node Ei encodes a dis-
tinct spatial episode comprising the active visual template and descriptor
(V Ti , ϕi ∈ R192 ), the concurrent spatial-cell codes Agi ∈ RNx ×Ny ×Nz and
Ahi ∈ RNψ ×Nh from Eq. (23) and Eq. (24), the metric pose (xi , yi , zi , ψi ) de-
coded from these activities by the readout above, and the timestamp ti for
temporal ordering.    Table 5 xes the elds each record carries, their units,
the module that writes them, and which of them a later stage may rewrite.
   Experience Creation and Linking.                 A new experience is created when
the current representation diers suciently from all existing ones, the crite-
rion combining visual and spatial evidence:

     Create new experience if       dcos (ϕt , ϕj ) > τV T      for all j ∈ E
                                                                                            (27)
                                    or ∥(x̂t , ŷt , ẑt ) − (xj , yj , zj )∥ > dthresh

where τV T   = 0.08 is the visual template matching threshold and dthresh a
spatial distance threshold (typically 0.5 m).              Consecutive experiences are
linked by a directed edge whose weight is the pose increment δ i→i+1 = (xi+1 −
xi , yi+1 −yi , zi+1 −zi , ψi+1 −ψi ); the relaxation below acts on these increments
rather than on node poses, which is what lets the correction be written as a
single map on the edge sequence.
   Loop Closure Detection.            A closure is detected when the current tem-
plate matches a previous experience beyond a minimum temporal separation,
so that trivial self-matches are excluded:

               Loop closure detected if ∃j : dcos (ϕt , ϕj ) < τloop
                                                                                            (28)
                                                     |t − tj | > Tmin
where τloop = 0.05 (stricter than the creation threshold, to reduce false pos-
itives) and Tmin   = 50 frames (2.5 s at the 20 Hz CARLA cadence of Sec-
tion 3.5.2; 5.2 s at the 9.6 Hz KITTI 07 rate). An accepted closure adds a
loop edge carrying the pose residual


                   Tloop = (x̂t − xj , ŷt − yj , ẑt − zj , ψ̂t − ψj ),                    (29)


which is zero when the increments already agree with the match, so a nonzero
residual measures the drift accumulated along the path.
   Relaxation as one projection.             For the node-level map, removing that
residual means reconciling the sum of the increments along P                      = {j, . . . , t}

                                            31
Table 5: The ve records the system writes, with the unit each carries, the module that
writes it, and whether a later stage may rewrite it. The rst three rows are the experience
graph, the fourth the cell layers, the fth the gate constants; together they are the three
auditable forms named in Section 1. Edges and decisions are append-only: a correction
changes a pose eld or an activity, never the record of why it was made.

Record              Content                        Unit           Written by    Rewritable

Experience node     id, timestamp, metric          , ms, m,      lter and     pose only
                    pose, template id,             rad,          pose
                    192-D descriptor                              readout
Sequential edge     relative pose increment        m, rad         EKF           no
                    between consecutive                           increment
                    nodes
Loop edge           candidate similarity,          , frames,     loop module   no
                    persistence streak,            deg, bool, m
                    orientation dierence,
                    accepted ag, residual
Cell layers         grid-cell and                  rate           attractor     yes (state)
                    head-direction activity                       update
Gate constants      τV T , τloop , 15-frame        , frames,     oine         only by
                                    ◦
                    persistence, 60                deg            sweep         re-tuning
                    orientation




with Tloop , and the correction that moves those increments least distributes
                                −1    ⊤
the mismatch evenly, δ ← δ −n 1(1 δ −Tloop ). That map is the orthogonal
projection onto the increment sequences that close the loop, so one applica-
tion leaves nothing for a second pass; node positions follow from the prex
sum, yaw enters additively so the correction is rst order in ψ , and the spatial
layers are re-anchored by writing the corrected pose back as a bump. Sup-
plementary Section S.6 carries the derivation. No number reported in this
paper comes from this operator: the deployed line below is frame-based and
corrects by Sim(3) re-anchoring instead.
    Deployed Loop-Closure Line: Frame-Based Candidates.                           The for-
mulation above describes the node-level reference map, but every loop re-
sult in this paper comes from a frame-level line, and the two threshold sets
are kept apart on purpose.            τV T = 0.08, dthresh = 0.5 m, τloop = 0.05 and
Tmin = 50 belong to the node-level reference formulation, which runs in the
released MATLAB code and over which the relaxation above is dened; the
reported numbers are governed instead by τ = 0.94, arcmin = 50 m, the 15-
                                ◦
frame persistence length, the 60 orientation gate and the 35 m budget, and




                                              32
no relaxation is executed on them. The rst set should be read as a descrip-
tion of the biological reference, the second as the conguration every table
was measured under. Each frame carries a frozen DINOv2-S scene embed-
ding et , with a head ne-tuned on simulation data under the same train-once
                                                ∗
protocol as the scale branch. Its candidate is j  = arg maxj cos(et , ej ) over
frames whose EKF-odometry arc-length separation exceeds arcmin = 50 m,
which replaces the Tmin frame gap, removes trivial self-matches and keeps the
far-history search exhaustive; detection is thus decoupled from node creation,
and the gate chain sees dense per-frame evidence.
   Four-Gate Chain.       A candidate becomes an accepted loop event only if
it passes four xed gates, all thresholds set once across the ve scenarios:


           accept(t, j ∗ ) ⇐⇒ cos(et , ej ∗ ) ≥ τ ∧ streak(t, j ∗ ) ≥ 15
                               ∧ |∆ψtj ∗ | ≤ 60◦ ∧ (t − j ∗ ) ≥ 300,        (30)


where τ   = 0.94 sits between the false candidates observed at 0.9070.935
and the strong genuine revisits at ≥ 0.949. Two bounds sit outside Eq. (30):
                                    P
a cumulative correction budget       i ∥ci ∥ ≤ 35 m over the trajectory, and
deduplication of historical anchors, each past frame anchoring at most once.
The map-distance gate of an earlier build, a xed radius around the query
                                                       9
position, is switched o in every reported run (R = 10 m in the released
conguration): once the map has drifted, a genuine revisit sits far from its
recorded pose while a false match can sit close, so the test inverts sign and
rejects exactly the events it was meant to keep, and the 300-frame minimum
separation replaces it as a scale-free substitute.
   Each gate removes a dierent failure mode. Persistence separates a real
revisit from noise, since a genuine one keeps a streak of high-similarity frames
whereas perceptual aliasing ickers in single frames or short bursts, so ≥ 15
consecutive candidates (±10 tolerance) are demanded, a rule with no scene-
specic constant and therefore portable across domains.          Geometry is the
last lter, because reversed trajectories and implausible layouts can pass
                                        ◦
a similarity test on their own, so a 60 heading check rejects them while
admitting same-direction and moderately oblique revisits, and the budget
caps what any single wrong acceptance can inict. The chain is conservative
on purpose: on KITTI 09 it admits exactly one event out of the seventy-seven
frames that clear the similarity threshold (seventy-three never assemble the
15-frame streak and three sit closer than the 300-frame separation), and the
event it admits is the genuine return to the start region (Supplementary



                                        33
Section S.3). On KITTI 07 the same accounting runs 152 threshold-clearing
frames down to one acceptance, 147 failing the streak and four the separation,
so on both real sequences the temporal gates rather than the embedding carry
the selectivity.       Table 6 collects the set, kept separate from the node-level
thresholds because the two govern dierent objects.


Table 6: The deployed loop-closure gate set, the conguration under which every reported
number was measured. These values are distinct from the node-level reference thresholds
of Section 3.8 (τV T    = 0.08, dthresh = 0.5 m, τloop = 0.05, Tmin = 50), which the released
MATLAB code uses and over which the node-level relaxation is dened (Supplementary
Section S.6).

                Role                                 Symbol       Value

                Embedding similarity gate            τ            0.94
                Minimum arc separation               arcmin       50 m
                Persistence streak                               15 frames (±10)
                Orientation gate                     |∆ψ|         60◦
                Minimum frame separation             t − j∗       300 frames
                                                                                    9
                Map-distance gate                    ∥c∥
                                                     P            disabled (10          m)
                Correction budget per sequence          i ∥ci ∥   35 m
                Pull-back step size                  β            1.0



    Injection.         An accepted event injects a one-shot translation correction
ctj ∗ (step size β = 1.0) that pulls the current segment toward the matched
node's map pose, writes a link edge into the experience graph, and hands the
event to the re-anchoring operator below; the corrected segment then enters
the drift-eld relaxation.
    Distributed Closure Drift Field.                 Each re-anchoring event resets the
incremental dead-reckoning state, so the raw output trajectory contains a
discrete correction step ci at frame fi .            These steps form an accumulated
staircase Ccum (f ) whose jumps are the dominant source of per-frame incon-
sistency between the corrected output and the ltering front-end, so each
step is relaxed into a continuous drift eld. For every recorded pulse ci at
frame fi with ∥ci ∥ ≤ Cmax , a raised-cosine ramp of duration Wi is applied,
                         (
                             1
                                                      
                             2
                               1 − cos(π(f − fi )/Wi ) , fi ≤ f < fi + Wi
            Fi (f ) =                                                                        (31)
                            1,                           f ≥ fi + Wi
and the corrected trajectory is
                                              X                   X           
                       p̂(f ) = pexp (f ) +        Fi (f ) ci −              ci ,            (32)
                                               i                  i: fi ≤f


                                               34
so each correction persists (the held level   ci is retained after the ramp)
while its onset is smoothed over Wi frames, and the staircase is replaced
exactly by the continuous eld.    The relaxation time is adaptive,   Wi =
clip(W0 + W⊥ ∥ci ∥, W0 , Wmax ), so larger jumps relax more slowly, mirror-
ing the slower re-consolidation of stronger spatial memories, with released
values (closed-loop benchmark conguration) of W0 = 100 frames, W⊥ = 0
frames/m, Wmax    = 4000 frames and Cmax = 2.0 m, and the per-sequence
sweep of Section 4 varying W0 ∈ [100, 2400] frames, W⊥ ∈ [0, 80] frames/m
and Cmax ∈ [2, 6] m. Each ramp is truncated at the trajectory end, Wi ←
min(Wi , fend − fi + 1), so the eld is fully relaxed by the nal frame and
no half-relaxed ramp leaves a terminal bias. Jumps with ∥ci ∥ > Cmax are
applied instantaneously and kept out of the eld, because large corrections
correspond to distant true closures whose early node positions are trustwor-
thy, whereas small corrections from nearby revisits and hash collisions are
uncertain and benet from slow relaxation. Sweeps show that attening all
steps degrades accuracy (Town01: +0.64% RMSE), while gating improves
per-frame RMSE over both the un-relaxed baseline and the EKF front-end
on all ve sequences.
   In the EKF-odometry mode (NLM_USE_EKF_ODO) the experience map
takes the fused EKF trajectory as its motion source and pins new nodes
to EKF map coordinates, so the path integrator and the graph share one
metric reference and the drift eld corrects only the residual re-anchoring
steps on top of it.
   Closed-Loop Re-Anchoring.         Each pulse above translates the subse-
quent trajectory but changes neither its global scale nor its orientation, so
the monocular scale ambiguity keeps accumulating between loops. A loop-
triggered operator acting on the output trajectory complements it, and its
form depends on how much residual the closure left behind. When the resid-
ual stays within the metre-level uncertainty a well-behaved graph already
carries, the operator ts a similarity transform between the anchor window A
(the rst win moving frames after the static prelude) and the current window
C (the win frames ending at tnow ), A ≈ σsim (CRP )+t with σsim ∈ [0.05, 20],
and applies it to the segment that follows, preserving the shape of the track
while removing a residual scale or orientation oset. When the residual ex-
ceeds 30 m that t becomes the wrong instrument, because the two windows
no longer describe the same stretch of road and the tted scale absorbs the
mismatch: on a 1101-frame circuit it came out near 1.5 and stretched an
830 m track to 1245 m. In that regime the operator anchors position instead,


                                     35
pulling the pose at tnow onto the historical pose at told that the loop matched,
ramping the displacement ∆ = p(told ) − p(tnow ) linearly to zero over the win
frames preceding tnow , and carrying the same oset through the remainder
of the trajectory, corrections applied chained so that a later closure sees the
trajectory already corrected by the earlier one. The transition length keeps
the correction from appearing as a step:     at win   = 60 frames, about two
seconds at the sequence's frame rate, the track shortens to 975 m and the
shape-only error to 16.6 m before the smoothing pass, whereas a 250-frame
ramp over-corrects the intermediate segment and a 500-frame ramp desta-
bilises the tail. Because each accepted loop is a genuine revisit of the same
physical location, both forms are global consistency corrections that use no
ground-truth information, and on loop-free routes both are strict no-ops.
   Pose-Graph Smoothing.           A re-anchoring places the residual where
the closure says it belongs, but it does so by moving a whole stretch of
track, which leaves a step at the joint and leaves the increments inside that
stretch untouched. A graph pass closes the layer, and its form is constrained
by a degeneracy that a position-only objective carries.     If the nodes hold
positions alone, the odometry edges are the consecutive increments of the
corrected track at unit weight and the loop closure asserts zero displacement
between told and tnow , then the objective is quadratic and its exact minimiser
is not a bent track but a contracted one: scaling the whole chain toward
its centroid lowers every increment residual while leaving the curvature term
untouched, and on this sequence the exact solve returns a track under 2 m
                                                         2
long. Adding the second-order prior λ∥pi−1 − 2pi + pi+1 ∥ does not remove
the degeneracy, because a uniform contraction has zero curvature; it only sets
how far along that direction the minimum sits. The pass we run therefore
makes the graph metric rather than merely smooth.        Nodes carry position
and yaw, odometry edges pin the increment expressed in the body frame of
the earlier node, so that the length of every edge is xed and contraction
is infeasible, the loop edge pins the relative oset recorded in the accepted
event, and the same curvature prior with λ = 16 sets how much bending the
track is allowed.   The residual is no longer linear in the yaw, so the solve
is a GaussNewton iteration from the pulled-back track, a few seconds on
1101 nodes rather than a single sparse linear solve, and it converges to the
nearest bent solution instead of the contracted one. The two constants do
dierent jobs and neither is scene-tuned: ωloop = 100 sets how hard a closure
pulls against the increments, λ how much curvature the track is allowed. On
KITTI 07 the pull-back alone leaves a 975 m track at 16.64 m in shape and


                                      36
19.14 m rigid; the graph pass returns 880 m, 13.94 m and 17.68 m.        The
curvature weight is a plateau rather than a tuned peak: at λ = 1 the pass
returns a 939 m track with 15.64 m in shape, at λ = 8 893 m and 14.40 m, at
λ = 16 880 m and 13.94 m, at λ = 32 846 m and 13.77 m, and at λ = 80 783 m
and 14.84 m, with the rigid caliber moving in step (18.59, 17.80, 17.68, 17.91
and 19.55 m). The reported setting sits at the minimum of both calibers over
that sweep rather than at a value chosen to atter one of them. The pass
runs only where a re-anchoring ran, so on the four CARLA sequences, whose
loop residuals sit inside the dead band, it is not invoked and their reported
numbers are unchanged.



4. Experiments and Results
   We evaluate NeuroLocMap on six scenarios spanning simulated ur-
ban driving (CARLA Town05/03/07/10HD) and two real-world driving
sequences (KITTI 07 and KITTI 09).        The rst ve are the ones every
constant in the system was xed on; KITTI 09 enters only as a held-out
sequence, with the embedding untuned and τ untouched, and it is reported
for exactly that reason. The full system couples the vestibular-visual EKF
core with two higher-level corrections: an online monocular scale branch (a
lightweight regression head over a frozen depth foundation model, trained
once on simulated data and frozen at deployment), and an experience-map
loop-closure line built on learned scene embeddings.    Both corrections are
trained oine and frozen at deployment.     On the four towns they are the
simulation-trained versions; on real imagery only the loop-closure line is de-
ployed, the scale head being switched o wherever real imagery is evaluated
(Section 4.6). The KITTI 07 row is the one exception on the embedding side:
it uses a 128-d head ne-tuned on that drive and is marked as an in-sample
bound in Table 11, with the untuned counterpart reported in Supplementary
Section S.3.


4.1. Experimental Setup and Datasets
   Implementation Details.       All experiments are conducted on a single
laptop workstation (Intel Core i9-14900HX CPU, 32 GB RAM, NVIDIA
GeForce RTX 5070 Laptop GPU); the deployed SLAM pipeline runs on CPU,
and the frozen depth and embedding features are precomputed oine, so no
GPU is used at run time. The LSTM temporal module uses manually-tuned
xed gate values (input=0.55, forget=0.60, output=0.92) rather than learned



                                     37
parameters. Measured end-to-end throughput of the reference implementa-
tion, timed over the pipeline alone with the nal evaluation and plotting
excluded, is 6776 FPS on the four CARLA towns and 39 FPS on KITTI 07,
whose denser map (929 templates) makes template matching the dominant
growing cost.
   Baseline Methods.      We compare NeuroLocMap against four baselines.
EKF core only is the same 10-state lter of Section 3.5.3 with the deep scale
head and the experience map disabled. It is an ablation of our spatial mod-
ules, not a separate method. VO is ORB-based monocular visual odometry
with epipolar pose recovery (Essential matrix + recoverPose), without iner-
tial fusion or loop closure. EKF+scale drives the same lter's scale state from
the head of Section 3.6 with no loop closure, which isolates the scale branch.
The loop-closure line alone completes the set. Per-branch parameters of the
shared lter are those of Table 3 and are not re-tuned per baseline.
   Implementation-Level Fairness.          For all methods, we use the same
synchronized sensor streams and timestamps. Baseline trajectories are gen-
erated by our Python pipeline: on CARLA they are recorded during data
collection (the EKF fusion baseline to fusion_pose.txt, the VO baseline to vi-
sual_odometry.txt, and the ground truth to ground_truth.txt); on KITTI 07
the same EKF/VO pipeline is run oine on the raw public sequence with
identical conguration.   The evaluation then loads these trajectories and
compares them against NeuroLocMap under identical sequences, ensuring
dierences reect algorithmic design rather than data or timing mismatches.
All reported CARLA numbers correspond to data collected with the nal
EKF implementation (single global hyper-parameter set shared by all maps;
collection parameters as specied in Table 8), so the numbers in Table 11
are reproducible from the asset bundle described in the Data availability
statement for the shipped artifacts, and the carried cells are marked in the
repository's REPRODUCE.md.
   Evaluation Datasets.      We evaluate on the six scenarios of Table 8, the
four simulated CARLA towns [57] with ground-truth poses and synchronized
IMU-camera data, all re-collected under one protocol and one background-
trac setting, and two real KITTI drives. The towns were chosen so that
each stresses a dierent error source: Town05 (486 m) crosses the same com-
mercial streets repeatedly and is therefore the loop-richest route, Town03
(474 m) threads narrow alleys where viewpoint changes are strong, Town07
(618 m) is a low-texture suburban loop in which revisits are visually am-
biguous, and Town10HD (452 m) is an open layout with essentially a single


                                      38
revisit. KITTI Odometry Sequence 07 [58] supplies 692 m of real highway
driving over 1101 frames, rich in visual features but poor in loop opportuni-
ties, which is precisely what makes medium-length real trajectories hard for
systems developed on simulation. KITTI 09 supplies 1705 m of real urban
driving over 1591 frames in the same city, driven on a closed loop that returns
to its start, and it is the one sequence that entered no sweep and no training
step.
   Planarity of the evaluated routes.        The 4-DoF model assumes that
pitch and roll stay small, and here the assumption is measured on the ground
                                                             ◦
truth (Table 7). Three of the ve tuned routes sit inside a 5 band and two do
not, a route counting as outside as soon as either axis leaves the band, which
                                               ◦                             ◦
is the case for Town03 on pitch alone (10.02 while its roll stays at 1.51 )
and for Town07 on both, Town07 by a factor of three, so the assumption is
not uniformly satised and this paper does not treat it as though it were.
                                                                  ◦
The held-out KITTI 09 joins the outside group as well, at 8.00 of roll and
8.10◦ of pitch on its raw navigation solution, which is why its entry carries a
footnote rather than a row in the same count.
    The distributions separate two cases that a maximum cannot. On Town07
                                                                     ◦
the band is crossed on 1.3% of frames and the 99th percentile is 5.05 , so
        ◦
its 15.5 maximum is a spike lasting 0.55 s; the 62 frames above the band
span four stretches and 3.10 s in total, they account for 14.3% of the route's
21.66 m of accumulated vertical path, and the 9.86 m range of that route is
                                                 ◦
built elsewhere by stretches that stay inside 5.2 . On Town03 the band is
crossed on 11.3% of frames, all of them inside one continuous stretch from
                                                                          ◦
52.4 to 80.6 s, with the pitch negative throughout and lying between −5.0
            ◦
and −10.02 ; that stretch covers 49.45 m of route and drops 7.15 m, a grade
      ◦
of 8.2 , and it accumulates 7.18 m of vertical path, which is 85.4% of the
sequence's 8.40 m of that quantity.    The 8.01 m in Table 7 is a dierent
quantity and the two are not interchangeable: the range between the highest
and the lowest point of a route counts only its endpoints, whereas the path
sums every step, so a stretch can carry most of the path while accounting for
less of the range. Town03 is therefore a sustained descent rather than a body
                                      ◦
rocking on level ground, and the 0.11 agreement between its p95 and p99 is
what a plateau looks like rather than a tail. KITTI 07 keeps its maximum
            ◦
roll at 4.35 , 0.65° inside the band, and no frame of it crosses the boundary.
   None of this puts the 4-DoF model outside its specication, but it does
say what the specication costs. Pitch and roll are carried in the state and
                                                                ◦
pinned level by row U of Table 3, so a route that holds a 10 attitude is


                                      39
one the model declines to represent rather than one it fails to estimate; the
vertical translation channel is frozen in the same way, so the two freezes are
                   ◦
not free. On 8.2 of pitch the gravity component that a level attitude fails
                      ◦          2
to cancel is g sin 8.2 ≈ 1.4 m/s of horizontal specic force, and a lter that
ignored it across the 28.3 s of that stretch would accumulate on the order
of 40 m/s of velocity error. What the reported run shows instead is a nal
error of 15.3 m on that route, and that number is the measure of how much
of the leak the per-frame VO observation absorbs:        the leak is a constant
bias rather than a growing drift, and the observation pays it down on every
              ◦
frame. The 5 band is therefore a design width with demonstrated margin:
      ◦
at 8.2 the bias adds about 0.07 m/s of velocity per frame, still an order of
magnitude below the noise one update carries, and the run lands at 15.3 m
all the same. Town03 is the route where a genuine descent meets both, so the
cost of the descent sits inside the error reported for that route, and the 8.40 m
of accumulated vertical path that the clamp refuses to track is the measured
size of what is given up. What limits the consequence is what the lter does
with the vertical channel: z and vz are propagated and clamped rather than
observed, so altitude is never estimated and no claim here concerns it, both
calibers absorb a constant vertical oset through their translation term while
only the rigid one is exposed to accumulated vertical drift, and the height
axis of the head-direction layer is nominal for the same reason (Section 3.7).
A route with sustained grade thus costs this framework its vertical estimate,
which is one of the reasons the state is called 4-DoF rather than 3-D: the
four degrees are the three translations and the heading, and the altitude is
among them only because it is propagated, never estimated.
   What the same signals give without observation.              The cost of the
frozen channel is measurable: a pure inertial copy integrates the same aligned
IMU stream at 20 Hz for the full 250 s of each route, given only the rst-frame
attitude and the initial velocity from the reference, with no bias estimation
and no gravity update. It stays within 1.01.6 m at 10 s and 4.77.6 m at 30 s
on all four towns, which is the horizon over which 20 Hz integration alone
carries useful information, and then diverges:     696 m on Town05, 1.29 km
on Town03 and 1.34 km on Town10HD by the end of the sequence. Town07
separates from the rest by a factor of 74 to 142, and it is the route whose peak
             ◦
pitch is 15.5 : it sits inside the same short-horizon band as the others (1.58 m
at 10 s, 4.68 m at 30 s) and then leaves it, reaching 414 m at 60 s and 98.7 km
at 250 s. Over that window the error grows 238-fold while elapsed time grows
                                  2
4.17-fold, against 17-fold for a t integral, and no single polynomial order ts


                                       40
Table 7: Measured planarity of the evaluated routes: extremes of the ground-truth roll
and pitch, and the vertical excursion of the ground-truth trajectory, taken as the range
                                                                                ◦           †
between its highest and lowest altitude.        Two CARLA towns leave the 5         band.       The
KITTI 09 gures come from its raw navigation solution, because that drive was assembled
with its poses in the camera frame rather than the vehicle frame used for 07, and they
                                                                                            ◦
show why the 4-DoF restriction costs more there than on 07: both angles reach 8                 and
the route climbs 47 m, yet the loop gate still admits exactly one event.


                    Sequence         max |ϕ| (◦ )    max |θ| (◦ )   ∆z (m)
                    Town05              0.46            0.56         0.03
                    Town03              1.51            10.02        8.01
                    Town07              15.20           15.54        9.86
                    Town10HD            0.38            0.49         0.01
                    KITTI 07            4.35            1.88         0.72
                               †
                    KITTI 09            8.00            8.10        46.74




the whole window: the growth is steepest between 60 and 120 s and relaxes
towards quadratic afterwards, because the leak is not a constant acceleration.
    Attitude error itself grows with time in this diagnostic copy, because
nothing pins it, so the horizontal acceleration error g sin δθ grows with it and
position integrates one order above the quadratic a xed tilt would give. The
reported lter is the opposite case: its attitude is pinned level by row U of
Table 3, so its leak is a constant bias of the size computed above rather than
a growing one, and the visual observation pays it down frame by frame; the
98.7 km and the 15.3 m describe the same inertial stream under two lters
that dier in whether attitude may drift and in whether an observation pays
the resulting bias down, and on these routes the second dierence decides
the order of magnitude. This is why the frozen-gravity assumption is stated
as a scope condition rather than as a modelling convenience, and why every
reported run keeps an observation in the loop. The script and its output are
src/imu_dead_reckoning.py and imu_dr.json.
    Evaluation Metrics and Alignment Calibers.                              We use the stan-
dard SLAM metrics: Absolute Trajectory Error (ATE, RMSE after align-
ment) [59], terminal drift rate (terminal error normalized by trajectory
length), and Relative Pose Error (RPE, frame-to-frame consistency). Neu-
roLocMap recovers the metric scale online, so the alignment protocol is
itself part of the claim.          We therefore evaluate every method under two
calibers, each estimated over the full trajectory and applied consistently to
all methods. One caliber is a full Sim(3) ret (rotation, translation and one



                                                41
Table 8: Dataset Characteristics and Evaluation Scenarios. All CARLA scenarios were re-
collected with the nal EKF implementation at a commanded speed of 12 km/h and with
background trac (20 autopilot vehicles + 20 kinematically driven pedestrians); frames
are logged at 20 Hz and include the stationary start-up window and slow turning segments,
so the mean along-route speed is below the commanded value (6.58.9 km/h realized across
the four towns); KITTI is a xed public benchmark. Loop links counts the loop-closure
                                                             †
edges admitted by the persistence and orientation gates.         KITTI 09 enters no threshold
sweep and no training step, so its single link is the one piece of evidence in this table that
no constant was tted to.


 Dataset        Environment     Length Frames Characteristics

 Town05         Urban mixed     486 m     5000    Loop-rich route, 7 loop links
 Town03         Urban alleys    474 m     5000    Narrow alleys, view change, 7 loop links
 Town07         Suburban loop   618 m     5000    Low-texture loop, 7 loop links
 Town10HD Urban open            452 m     5000    Open layout, one revisit, 1 loop link
 KITTI 07       Highway         692 m     1101    Real-world highway, 11 map links
            †
 KITTI 09       Urban loop      1705 m    1591    Held-out second drive, 1 map link




global scale, Umeyama/Procrustes), whose tted scale absorbs any global
scale error by construction, so it measures trajectory shape and serves as
an upper bound for every method.              Recasting the same comparison as an
SE(3) rigid alignment (Kabsch, rotation and translation only, no scale)
removes that escape, because no aligner can rescue a trajectory whose met-
ric scale is wrong, so the caliber tests metric-scale recovery directly.                  Our
metric-localization claim is stated in the SE(3) caliber, where NeuroLocMap
beats the EKF without any post-hoc tting.                 We do not claim a globally
scale-perfect system. Residual global scale errors remain, with Sim(3)-tted
factors between 0.79 and 1.92 across scenarios, so the Sim(3) numbers should
be read as the shape-only upper bound.
    Where the constants come from.                 The numbers this framework holds
fall into four groups, kept apart here because they carry dierent weight. The
frequency split, the two kernel widths, the projection threshold and the gain
ratios that place the crossover at 1.6 Hz belong to the biological arrangement
the design copies, taken from the vestibular physiology cited in Section 3.4
and the attractor literature cited in Section 3.7, and nothing in the reported
pipeline adjusts them. A second group is hand-set and structural: the persis-
                                 ◦
tence length of 15 frames, the 60 orientation gate, the 300-frame minimum
separation and the 35 m budget per sequence were xed by inspecting accep-
tance behaviour, not by search; a xed map-distance gate is not in this group



                                             42
because the reported runs switch it o, a constant radius having proved un-
reliable once the map drifts. A third group was swept on the ve sequences
that xed them, namely the embedding threshold τ = 0.94, the three weights
W0 = 100, W⊥ = 0 and Cmax = 2.0, and the two chi-square gates 9.21 and
13.82. That sweep used those ve sequences and never touched KITTI 09,
which is the one held-out set in this paper, so these values are not claimed
to be optimal anywhere else, and a reader carrying the system to a new sen-
sor suite should expect to re-sweep them. The fourth group is learned, the
frozen DINOv2-S embeddings and the two small heads, which are simulation-
trained for the town results; the KITTI 07 in-sample row uses an embedding
head ne-tuned on that drive, as agged in Table 11 and Supplementary
Section S.3. The statement in Section 3.5 that nothing in the lter is tted
refers to the rst two groups, which govern every reported run, and not to
the third, which decides when the loop line accepts a match.


4.2. Performance Results and Analysis
   The design stack, one module at a time.          Before any comparison,
Table 9 reads the four towns as a ladder:   monocular VO, the vestibular
visual core, the scale branch, the loop line.   Every rung adds one design
and nothing else, so each entry in brackets is that module's contribution on
the same route, and reading the table that way is the ablation the design
asks for. The pattern is uniform across the four towns. The core removes
between 3.82 and 25.74 m; the scale branch removes a further 4.17 to 24.34 m
and is positive everywhere; the loop line lands between −2.03 and +0.85 m,
positive on Town07 (there the loop line made the error larger) and zero
on Town10HD. On these routes the metric margin is carried by the scale
branch, and what the loop line is asked to do is not to shave metres o a
route already in metric agreement but to close revisits separated in time,
which is the quantity Section 4.5 measures on its own benchmark.
   Five repeats per town.      Table 10 repeats each town ve times: the
archived run that xed the constants, plus four re-collections from the same
start pose with only the background trac re-seeded. The routes themselves
dier, 473 to 604 m on Town03 and 440 to 626 m on Town10HD, because the
planner reacts to the trac it meets, so the spread measures the congura-
tion's behaviour across routes rather than the same route twice. The reading
is narrow and worth stating in one line: on Town10HD the loop line is lower
in four of ve runs and equal in the fth (−0.64 ± 0.58 m), while on Town03
the four negative runs sit between −0.26 and −0.76 m and a single run at


                                    43
Table 9: Ablation ladder on the four towns (Sim(3) ATE RMSE, m). Each column adds
one design to the column before it, and the bracketed value is that module's marginal
contribution on the same route; a positive ∆ means the module made the error larger. VO
is monocular ORB odometry, Core is the ten-state lter with neither correction, +Scale
switches the scale branch on, +Loop is the full system. The rows are the archived single
runs of Table 11; ve-run dispersions are in Table 10.

            Route        VO        +Core           +Scale          +Loop
            Town05      48.26   44.44 (−3.82)   20.10 (−24.34) 18.07 (−2.03)
            Town03      49.10 23.36 (−25.74)    16.07 (−7.29)   15.31 (−0.76)
            Town07      50.07   40.64 (−9.43)   27.90 (−12.74) 28.75 (+0.85)
            Town10HD 35.86 18.61 (−17.25)       14.44 (−4.17)   14.44 (0.00)




+2.84 m cancels them (+0.15 ± 1.52 m). The one large deviation, 38.33 m on
Town03's second repeat, is the lter rather than the loop line, EKF+scale
reading 35.49 m on the same run: the car was shepherded into a 475 m route
and the core itself diverged, so the run is reported as it stands rather than
trimmed. The medians read the same way, 21.97 against 22.23 m on Town03
and 12.69 against 13.51 m on Town10HD, so the sign of the comparison does
not depend on that outlier, and on the divergent run the drift is 8.1% of its
475 m route against 3.2% on the archived one. The archived row is not an
independent sample, since it is the run that xed the constants; Town05's
ve repeats appear in the note to Table 11, because its archived run is the
one carried in the ladder. At this sample size a paired dierence is resolved
only above roughly 2 m, which is the width the condence intervals span; the
Town03 and Town05 loop margins from single runs sit below that line, and
the paper therefore does not claim them as gains.
    An audit in practice.         The second Town03 repeat is the run with the
largest error, and it can be attributed without re-running anything. Table 9
xes what the loop line is worth on this town (−0.76 m on the archived route),
so a 38.33 m error cannot be a closure error. Table 10 gives the same-run
comparison, where EKF+scale reads 35.49 m, so the core already carries the
error before any closure is applied; the route lengths in the same table, 475 m
against 474 m archived, say that the planner met dierent trac rather than
that the lter was handed the same path twice.              The verdict is to report
the run as it stands; the record behind it is three tabulated quantities read
across two tables, with no re-run. This is the operation the paper means by
auditability. Section 4.6 applies it where the loop line itself goes wrong, and
for the real drives the gate's own record adds the candidate list of Table 14.


                                           44
Table 10: Five runs per town under one protocol (Sim(3) ATE RMSE, m). The archived
row is the run that xed the constants; the other four are re-collections from the same
start pose with only the background trac re-seeded. ∆ is NLM minus EKF+scale on the
same run, so a negative value favours the loop line. Len is the ground-truth route length of
that run; ATE/L is the same RMSE as a percentage of it, written NLM/EKF+scale. The
mean line of each block gives mean ± one standard deviation and the paired dierence
with its sign count. Medians are 21.97 vs 22.23 m on Town03 and 12.69 vs 13.51 m on
Town10HD, so the mean gap follows a handful of runs rather than a shift of the whole
distribution. Route lengths dier between runs because the planner reacts to trac.

 Town         Run           NLM       EKF+scale              ∆           Len (m)   ATE/L

 Town03       archived      15.31         16.07          −0.76             474     3.2/3.4
              s1            15.38         15.84          −0.46             604     2.5/2.6
              s2            38.33        35.49           +2.84             475     8.1/7.5
              s3            22.57        23.18           −0.61             473     4.8/4.9
              s4            21.97        22.23           −0.26             559     3.9/4.0
              mean       22.71 ± 9.39 22.56 ± 7.98 +0.15 ± 1.52 (4/5)                

 Town10HD     archived      14.44         14.44           0.00             452     3.2/3.2
              s1            16.07         16.38          −0.31             506     3.2/3.2
              s2            10.68        12.20           −1.52             626     1.7/2.0
              s3             8.65         9.22           −0.57             454     1.9/2.0
              s4            12.69        13.51           −0.82             440     2.9/3.1
              mean       12.51 ± 2.94 13.15 ± 2.67 −0.64 ± 0.58 (4/5)                




    Quantitative Performance.              Table 11 reports the comparison under
both calibers; the town rows are archived single runs, so the percentages be-
low describe those runs rather than a population-level gain. The full system
stays below the lter core of every row under the Sim(3) upper bound, by
6.8% (KITTI 09) to 59.3% (Town05), the 07 entry in that count being the
in-sample one agged in Table 11, and below the core of the four simulated
rows and the 07 row under the SE(3) rigid caliber, where an unrecovered
metric scale cannot be absorbed by the aligner, by 13.1% (Town10HD) to
33.9% (Town05); against monocular VO it wins on all six by 49.9% to 82.0%
(Sim(3)). Those six margins are measured against two dierent cores, the 07
row over the legacy pipeline and the 09 row over a true VIO, so the second
07 entry in Table 11 puts the same loop line over the true-VIO variant and
returns 21.83 m against 17.44 m, a 25.2% decit that the paragraph on base-
line choice below takes up.         The scale branch is the dominant contributor
on the towns: driving the EKF's scale state with the deep scale head alone
already removes 13.132.7% of the SE(3) error and 22.454.8% of the Sim(3)



                                            45
error, and loop closure adds a further margin on Town05 (−2.03 m) and
Town03 (−0.76 m), both measured under the same gate set that was swept
on these ve sequences, so they are in-sample margins rather than out-of-
sample gains. Both of those two margins sit below the resolution of the ve
repeats of Table 10 and are not carried as established gains. These headline
numbers hold under qualications worth stating plainly: on Town07, where
the scale branch alone is the strongest conguration, the loop line adds er-
ror (+0.85 m in the ladder's sign convention), analyzed in Section 4.6; on
Town10HD the loop contributes nothing in the archived run, the full system
and the scale-only ablation both reading 14.44 m under Sim(3), while four
of the ve repeats put it slightly ahead (−0.64 ± 0.58 m), so that town's
archived margin belongs to the scale branch and its repeat margin to the
loop line; on KITTI 07 the scale head does not transfer zero-shot to real
imagery (Supplementary Section S.1), so the full-system row there denotes
the loop line over the EKF core with the scale branch deliberately inactive,
and the margin quoted for it comes from a ne-tuned embedding rather than
a transferred one, which the table notes mark explicitly; and KITTI 09, the
one row where the loop line faces a sequence nothing was tuned on, returns
a 6.8% shape gain and a rigid-caliber result that is level to within 0.6%, the
split treated in its own paragraph below.
   Performance by Scenario Type.            On the four CARLA towns (452
618 m), NeuroLocMap cuts the EKF's error by 22.4% (Town10HD) to 59.3%
(Town05) under Sim(3), and by 13.1% to 33.9% under SE(3), while cutting
monocular VO's error by 42.668.8%.
   On the real-world 692 m highway (KITTI 07), NeuroLocMap runs with
the loop-closure line over the EKF core (the zero-shot scale branch is dis-
abled; Supplementary Section S.1), where that core is the legacy degrada-
tion pipeline detailed in Supplementary Section S.2 and takes its scale from
the depth-median initialisation rather than from the learned head, and the
system improves on it by 19.6% under Sim(3) (13.94 m vs 17.35 m) and by
6.2% under SE(3) (17.68 m vs 18.85 m), while beating monocular VO by
49.9% (27.84 m). The margin rests on correcting two defects that an earlier
build of this pipeline carried into the runs it produced on this sequence. The
perceptual loop never red at all, because acceptance required the candidate
to lie within a xed 10 m radius of the query while the track had drifted
72 m by the time it closed, so the geometric gate rejected every true revisit
and the loop line contributed nothing but template matches; binding the
radius to the observed drift instead of a constant lets the loop re at frame


                                     46
1065, where the embedding similarity to frame 7 is 0.975. The re-anchoring
then tted a Sim(3) from a xed opening window, which presumes every
loop returns to the start segment; on a 1101-frame circuit that presumption
is false, the tted scale came out near 1.5 and stretched an 830 m track to
1245 m.   Replacing that t with a position pull-back over a 2 s transition
leaves a 974.5 m track carrying 16.64 m in shape and 19.14 m under the rigid
caliber; a pose-graph smoothing pass then treats the closure as an edge of a
graph whose nodes carry position and yaw, whose odometry edges pin the
body-frame increments of the pulled-back track and whose loop edge pins
the relative oset recorded at the event, and solves it from the pulled-back
track by GaussNewton with a curvature term λ = 16. The pass brings the
track to 880.0 m and the error to the values above, converting a 19.1 m rigid
error into 17.7 m, because it removes the step the closure leaves at the joint
rather than merely relocating it.   This validates that the vestibular-visual
core plus learned loop closure remains eective on real-world driving, but
only as an in-sample bound: the 19.6% is bought with an embedding head
that has seen this sequence, and the same run with the untuned embedding
reaches 17.20 m against the same 17.35 m baseline, a 0.9% margin that is
the honest zero-shot number for this route.
   A held-out second real sequence.           KITTI 09 (1591 frames, 1705 m
of metric path, a large urban loop) was assembled from the raw sequence
through the released pipeline and evaluated under the conguration of the
ve earlier sequences with the embedding left untuned and τ untouched, so
no part of the run saw a frame of it.     The gate res once, at frame 1582
against frame 9, on a similarity of 0.982, which is the return to the start
region after 1573 frames and 1437 m of estimated travel, and the other 76
frames that clear the similarity threshold are silenced by timing rather than
by the embedding test, seventy-three of them never assembling the 15-frame
persistence streak and three assembling it but sitting inside the 300-frame
separation. Under the shape-only caliber the line takes the error from 40.13 m
to 37.40 m, a 6.8% margin over a public true visual-inertial pipeline that was
not built from ours, while monocular VO fails on the same drive (207.83 m in
Table 11) and is not a meaningful comparator there; under the rigid caliber
it lands 0.35 m behind that baseline (57.42 against 57.07 m), 0.6% of a 57 m
path, which is a level result rather than a scale gain.   The same sequence
run with the ne-tuned 128-d embedding, obtained by tting the linear map
from the 07 zero-shot vectors to the 07 ne-tuned ones and applying it here,
never res at all and stays at 40.13 m, which is the online counterpart of


                                     47
the oine recall of 0 per cent that Section S.3 reports for that head on
this sequence.   Two things follow that the single-sequence evidence could
not establish.   The gate does not fail to transfer: a constant xed on ve
sequences and an embedding trained on none of them both hold on a second
city sequence, and the loop they accept is a genuine revisit whose two frames
sit 3.4 m apart in ground truth, and the closure removes an oset of 68.4 m
from the drifted track to bring them together. And the size of the transfer is
modest, since a 6.8% shape gain and a rigid-caliber level result are not the
19.6% that the ne-tuned row reports, so the honest reading of the real-data
evidence is that the mechanism transfers while the margin on real imagery is
small enough to depend on which caliber the reader takes. Sweeping τ from
0.92 to 0.96 on this sequence releases the same single event each time, the
trigger sliding from frame 1578 to 1585, and moves the shape-only error only
between 37.22 and 37.53 m, so the margin does not rest on hitting one value
of the constant (Supplementary Section S.3).
   Which baseline the real row is scored against.             The KITTI col-
umn of Table 11 compares the loop line against the EKF core, a row that
comes from the legacy degradation pipeline of Supplementary Section S.2
and keeps its scale initialised from the depth median with the learned head
never writing, and the paper carries a second baseline, 17.44 m, the true-
VIO variant that takes no scale initialisation from the depth model. Against
that variant the loop line reaches 21.83 m under the Sim(3) caliber, a 25.2%
loss, and 40.91 m under SE(3) against its 43.79 m, a 2.88 m edge.        Both
pairings are stated because the choice between them decides the sign of the
real-data result in the shape-only caliber, and reporting only the favourable
one would make the claim depend on which baseline the reader has in mind.
What the pairing shows is that on real imagery the loop line buys global
consistency where the metric scale is unobservable and does not buy shape
accuracy against a public pipeline that was not built from ours, and here it
takes more than it gives, since that pipeline's shape is already better than
ours even before the loop res. An earlier build of this pipeline lost 30.3% in
that same pairing; the defects corrected above, together with the pose-graph
pass, narrowed the loss to 25.2% without turning it into a gain, so on this
pairing the loop line is not merely unprotable but costly, and the paper
says that rather than describing a margin that failed to appear. Which op-
erator spends the 4.39 m is measured here rather than left open, and it is
not the gate. The three stored stages of that one run separate the cost: the
true-VIO core reads 17.44 m over a 438.6 m track, the same run after the


                                      48
closure has been pulled back reads 23.40 m over 490.8 m, and after the graph
solve 21.83 m over 497.8 m, all under the shape-only caliber. The pull-back
therefore carries +5.96 m into this caliber and the graph recovers 1.57 m
of it, which is where the 4.39 m sits; the rigid caliber moves the other way
across the same three stages, 43.79 to 41.02 to 40.91 m. The mechanism is
the one the 09 row names. A closure that is a genuine revisit draws the tail
of the track onto an anchor in the already-corrected head, so the tail carries
a dierent scale from the head once the pull-back rescales it, and a caliber
that rets one global scale over the whole path charges for that per-segment
edit while the rigid caliber credits it: the same transform buys 2.77 m of
rigid error and pays 5.96 m of shape. What the gate decides is only whether
the edge is admitted, and on this pairing it admits the one edge it should;
the gate's own share is measured where it can be separated, on the legacy
core, where admitting and suppressing the constraints at the same threshold
spans 4.65.2 m in shape (Table 16). The three stages are the stored trajec-
tory les of that run and the split is reproducible from them (Supplementary
Section S.2). KITTI 09 gives the opposite sign in the same pairing, 37.40 m
against the 40.13 m true-VIO baseline, so the two real sequences disagree
on whether the loop line beats a scale-correct lter, and both are reported
rather than the one that agrees with the towns.
   Representative Performance Analysis.           Figure 4 contrasts two sce-
narios, Town05 (486 m, loop-rich mixed urban) and Town10HD (452 m, open
layout), with per-method metrics on the top row and the aligned per-frame
position error evolution on the bottom row.     On Town05 the full system
beats the EKF and monocular VO by 59.3% and 62.6%, and its experience
map holds 175 nodes over 175 visual templates with 7 accepted links. On
Town10HD it gains 22.4% over the EKF and 59.7% over VO, but the map
holds 481 nodes with a single accepted link and the EKF+scale row matches
the full system, so the entire gain comes from the scale branch while the loop
stays inert.   The two cases bracket the operating regime: loop-rich urban
driving, where experience-based re-anchoring adds global consistency on top
of the metric-scale correction, and open layouts, where the system reduces
to EKF+scale.
   Framework Internal Representations.          The topological structure of
the experience maps varies with scene revisiting structure:    the KITTI 07
highway map is far denser (949 nodes, 929 templates over 692 m, ∼1.3 tem-
plates per meter) than the CARLA maps (91481 nodes and templates, 17
accepted PR links), reecting the high sampling rate of a visually distinc-


                                     49
Table 11: Quantitative Performance Comparison Under Two Alignment Calibers (ATE
RMSE, m). KITTI 07 appears twice, once over each of its two cores, because it is the one
drive for which both a legacy and a public true-VIO baseline exist.

               Sim(3) full ret (shape-only upper bound) SE(3) rigid (metric-scale caliber)

Dataset        Ours    EKF+scale      EKF             VO            Ours    EKF+scale       EKF       VO

Town05         18.07      20.10       44.44          48.26          32.67       33.26       49.40    53.86
Town03         15.31      16.07       23.36          49.10          17.31       17.47       23.53    49.15
Town07         28.75      27.90       40.64          50.07          31.51       29.21       42.85    50.13
Town10HD   14.44          14.44       18.61          35.86          49.88       49.89       57.38    58.04
KITTI 07
         †
           13.94           n/a        17.35          27.84          17.68        n/a        18.85    38.35
KITTI 09
         ‡
           37.40           n/a        40.13         207.83          57.42        n/a        57.07 212.50
KITTI 07
           §
               21.83       n/a        17.44          27.84          40.91        n/a        43.79    38.35

   Bold = best of the four congurations in that caliber. NeuroLocMap stays below the lter core of
   every row under the Sim(3) caliber (+6.8% to +59.3%) and below the core of the four simulated
   rows and the 07 row under SE(3) (+13.1% to +33.9%), but the six Sim(3) margins are not measured
   against one baseline, since the 07 core is the legacy pipeline and the 09 core is a true VIO; the row
   marked § supplies the missing pairing, putting the same loop line over the true-VIO variant, where
   it trails by 25.2%. On the two real sequences the rigid caliber splits: KITTI 07 gains 1.17 m (6.2%)
   over the legacy core, while against true VIO the two sequences return results of opposite sign, 2.88 m
   in our favour on 07 and 0.35 m against on 09. On Town10HD the two leading SE(3) entries dier
   by 0.01 m, which is inside the resolution of a single run, so neither is marked as best there. It beats
   monocular VO on all six (+49.9% to +82.0% Sim(3)).
   † The KITTI 07 row uses the ne-tuned 128-d embedding, tuned on that sequence, so its margin is an

   in-sample upper bound rather than a transfer result; the same conguration with the untuned 384-d
   embedding reaches 17.20 m (Sim(3)) against the same 17.35 m baseline, a +0.9% margin (Section S.3).
   ‡ The KITTI 09 row is held out end to end: the 384-d embedding is the untuned DINOv2-S output,

   τ = 0.94 was xed on the ve earlier sequences, and no 09 frame entered any sweep. It is the only
   row in which the loop gate both res and is scored on a sequence it never saw.
   Anchored Sim(3) caliber (closed-loop benchmark only): both trajectories are anchored at the loop
   event, and the reported quantity is the terminal displacement between them.
   Drift rates (terminal error / length): NeuroLocMap 1.111.7% (Sim(3)) and 0.215.2% (SE(3)), versus
   1.613.3% and 5.019.0% for the EKF and 9.924.2% and 13.717.2% for VO.
   n/a: the zero-shot scale head is not deployed on either real sequence (Supplementary Section S.1),
   so both KITTI rows are the loop-closure line over an EKF core; the 07 core is the legacy pipeline of
   Section S.2, the 09 core the public true-VIO baseline. On Town07 the scale branch alone is strongest;
   elsewhere the full system is best. The three 40.13 m entries in the 09 column are the same run with
   the constraint o, not a transcription.
   § The second KITTI 07 row runs the same ne-tuned loop line over the public true-VIO pipeline:

   21.83 m under Sim(3) against 17.44 m, a 25.2% decit, and 40.91 m under SE(3) against 43.79 ma
   loss in shape rather than in scale, since the better core leaves less for closure to correct. Its VO column
   repeats the row above.
   Every value is a single run. Town05 is the archived 486 m run, not one of the ve xed-start repeats;
   across those repeats the full system reads 21.94 ± 9.32 m, EKF+scale 21.01 ± 7.44 m, and the paired
   loop margin is +0.93 ± 2.31 m (95% CI −1.94 to +3.79), unresolved in sign and not counted as a gain,
   while the scale branch leads the core by 9.922.0 m in every repeat.




                                                    50
tive, non-repeating scene. On loop-rich urban maps, the accepted re-anchors
provide the global constraints that relax accumulated drift between revisits.
The bio-inspired spatial cell representations demonstrate characteristic peri-
odic ring patterns at dierent spatial scales (1.5 m to 12 m wavelength) for
grid cells, and orientation-selective neural activity for head direction cells,
conrming successful integration of vestibular (IMU) signals for orientation
estimation.
   Computational Performance and Complexity Analysis.                Table 12
details per-module timing measured with the MATLAB proler on KITTI 07
(250-frame subset; the densest map, hence the heaviest template-matching
load). All per-module timings in Table 12 refer to the MATLAB reference
implementation (the xed-weight vestibular-fusion baseline). The deployed
SLAM pipeline runs on CPU, with the frozen depth and embedding features
precomputed oine. The deployed Python front-end was timed on its own
over the rst 250 frames of the same sequence, three passes with the median
reported and OpenCV's default thread pool: image load 2.6 ms, ORB detec-
tion and description 6.0 ms, descriptor matching with the ratio test 3.2 ms,
essential-matrix RANSAC 3.1 ms, pose recovery 7.4 ms and pose accumu-
lation below 0.1 ms, which is 22.4 ms per frame or 44.6 FPS. That gure
spans image input to the input of the lter and nothing else: the spatial-
cell, template and experience-map stages that dominate Table 12 have no
Python counterpart in the released code, so the two numbers bound dierent
pipelines and must not be read as a speed-up of one over the other. The bot-
tleneck moves with the pipeline: pose recovery rather than the grid update is
the largest share of the front-end, which follows directly from the front-end
having no spatial-cell stage. Neither the two MATLAB timing drivers nor
the Python front-end timer is part of the released bundle, so both sets of
values are measured records, not re-runnable artifacts. The grid cell update
dominates the per-frame critical path at ∼49% of proled time owing to the
3D continuous attractor dynamics, followed by image input with CLAHE
enhancement at ∼22% and ventral template extraction at ∼20%, while dor-
sal scanline VO, the HDC update and the experience-map update with pose
readout each stay below 5% and the vestibular-visual fusion step is negligi-
ble (<0.1 ms). The deep components add negligible cost: the frozen depth
backbone and the scale head run outside the real-time critical path (the
head itself is <1 ms per frame on CPU), and the loop-closure line consumes
precomputed frame embeddings.




                                      51
Table 12: Per-module runtime measured with the MATLAB proler (KITTI 07, 250-frame
subset, densest map). Proler overhead inates absolute values; end-to-end wall-clock on
this sequence is 25.6 ms/frame (39 FPS). The CLAHE row times the proled reference
build, and the shipped MATLAB path substitutes a xed contrast stretch over the same
tile grid, so re-running the bundle does not reproduce that row. The Python front-end
gure in the text (22.4 ms/frame) covers a shorter pipeline, not a row of this table.

   Component                                                Mean (ms/frame)     Share

   Image input + CLAHE enhancement                                  7.5          22%
   Ventral template extraction & matching                           6.9          20%
   Dorsal scanline visual odometry (MATLAB ref. impl.)              1.5           4%
   Vestibular-visual fusion                                        0.06         <0.2%
   Grid cell update (3D CAN)                                       16.8          49%
   HDC update                                                       0.9           3%
   Experience map update + pose readout                             0.8           2%

   Total (proled)                                                 34.4         100%


    Theoretical Complexity.             The computational cost follows the data
ow of the pipeline: image preprocessing and scanline prole matching cost
O(HW ) at resolution H × W in the MATLAB reference implementation,
whereas the deployed Python front-end performs sparse ORB matching at
O(Nf · d) over Nf features and d-dimensional descriptors. The 3D attractor
dynamics are accumulated only around cells that already carry energy, so
their cost tracks the active set |A| rather than the 36 × 36 × 36 = 46656-
                                                                      3   3
cell volume: the excitation and inhibition passes together touch |A|(7 + 5 )
entries, and |A| is xed by the packet size and stays a small fraction of the
volume throughout a run. Template matching costs O(M · d) over M tem-
plates (91929) with d = 12 × 16 = 192, and graph traversal costs O(K)
                                              3   3
over K nodes (91929). The total O(HW + |A|(7 + 5 ) + M d) is therefore
bounded by the front-end and the template comparison in the asymptotic
sense, and the grid term does not grow with the volume; measured on the
deployed conguration, however, the grid update is the single largest share
of frame time, 16.8 ms and 49% in Table 12, because each active cell mul-
         3   3
tiplies 7 + 5 = 468 kernel weights, and the proler behind that table ran
on a 250-frame KITTI subset with sampling overhead, so the absolute g-
ure is an upper bound. A xed 10 × 10 covariance keeps every update at
O(103 ) whatever the feature count, whereas lters that augment the state
                                                                   3
with feature clones, MSCKF and VINS-Mono among them, pay O(N n ) and
carry Jacobians over every feature state.           It is this structure, against the



                                            52
                                  (a) Town05 Metrics (486 m, 5000 frames)                                (c) Town05 Error Evolution (aligned per frame)
                            25                                                                                             NeuroLocMap
                                                                                                  100                      EKF Fusion
                            20                                                                                             Visual Odometry




                                                                             Position Error (m)
           Value (scaled)
                            15                                                                          75
                            10                                                                          50

                             5                                                                          25

                             0                                                                           0
                                    RMSE    Drift     RPE     VT     Loops                                   0    1000 2000 3000 4000 5000
                                    (/10)   (%)      (x10)   (/10)                                                     Frame Number
                                 (b) Town10HD Metrics (452 m, 5000 frames)                              (d) Town10HD Error Evolution (aligned per frame)
                            50                                                                          80                 NeuroLocMap
                                                                                                                           EKF Fusion
                            40                                                                          60                 Visual Odometry




                                                                                   Position Error (m)
           Value (scaled)




                            30
                                                                                                        40
                            20
                                                                                                        20
                            10
                             0                                                                           0
                                    RMSE    Drift     RPE     VT     Loops                                   0    1000 2000 3000 4000 5000
                                    (/10)   (%)      (x10)   (/10)                                                     Frame Number


Figure 4:                   Representative performance for Town05 (486 m, loop-rich) and Town10HD
(452 m, open layout). Top row: per-method metrics (RMSE, drift, RPE, template/loop
counts);          bottom row:                       aligned per-frame position error.                                        On Town05 NeuroLocMap
(18.07 m, full system) is 59.3% better than the EKF (44.44 m) and 62.6% better than
VO (48.26 m); on Town10HD it reaches 14.44 m vs 18.61 m for the EKF (+22.4%), with
the EKF+scale row showing the gain there is carried entirely by the scale branch (single
inert loop link).




O(N 2 ) attention of learning-based methods, that allows CPU-only real-time
execution.
    Hardware Requirements and Deployment.                                                                                         The framework runs
its entire pipeline on CPU: memory is dominated by the runtime state of
the 3D grid-cell attractor network together with the visual template store.
This lightweight footprint enables deployment on embedded platforms (e.g.,
NVIDIA Jetson Nano, Raspberry Pi 4) where learning-based SLAM methods
requiring GPU inference (DROID-SLAM: 8 GB VRAM, TartanVO: 6 GB
VRAM) are infeasible.


4.3. Component Ablation
    Scale Branch vs. Loop Line.                                               Figure 5(a) decomposes the full system
on Town05 (486 m, Sim(3) caliber), where the full system reaches 18.07 m
and removing the loop line (EKF+scale, no closure) yields 20.10 m, so the



                                                                                53
loop line is worth only about 2 m on this route, while removing the scale
branch (loop line over the unscaled EKF core) yields 41.14 m, the bare EKF
44.44 m and VO 48.26 m. The decomposition locates almost all of the gain
in the scale branch, which removes 24.3 m of the total 26.4 m gap between
the EKF and the full system, consistent with the global scale being the
largest monocular error source on this route, while the loop line adds a fur-
ther −2.03 m on top of the scaled core, a real but secondary margin that
grows with genuine revisiting structure and disappears where there is none
(Section 4.6 quanties where it vanishes). That −2.03 m is a single-run dif-
ference, and ve xed-start repeats of this route return a paired dierence of
+0.93 ± 2.31 m between the two congurations, so the margin of this one run
is not distinguishable from the spread between runs (Table 11 note).     The
same decomposition holds on Town03 (full 15.31 / EKF+scale 16.07 / loop-
only 22.91 / EKF 23.36 m) and Town10HD, where the loop is inert and full
system ≡ EKF+scale (14.44 m).
   Learned Embeddings vs. Classical Descriptors.             Within the loop-
closure line, replacing the learned scene embeddings with classical ORB-
bag descriptors collapses the loop benet. On Town05 the ORB-descriptor
loop line yields 44.72 m, numerically indistinguishable from the bare EKF
(44.44 m) in a single run, and no signicance test is performed in this work.
The learned-embedding loop line reaches 41.14 m (Sim(3)). The persistence
and orientation gates do the same work in both cases, so embedding quality
decides whether a revisited street is recognized at all.
   Bio-Inspired Spatial Modules.           Table 13 ablates the two attractor
networks: replacing the grid-cell and head-direction readouts by their dead-
reckoning counterparts (the networks disabled, the rest of the pipeline un-
changed) degrades Town05 from 18.07 to 41.14 m, Town07 from 28.75 to
39.65/39.49 m, and Town03 from 15.31 to 22.77/22.54 m.           The two ab-
lation rows are nearly identical by construction:    the grid cells and head-
direction cells form a coupled position/heading encoder, so disabling either
collapses the same node-transition signal of the experience map. On the open
Town10HD layout the damage is smaller (14.44 → 18.60 m). On KITTI 07
the row does not move at all (13.94 → 13.94 m under either ablation), and
the reason is structural: the loop line writes its correction onto the output
trajectory after the experience map has been read out, so disabling a pop-
ulation changes the map without changing the delivered track. The KITTI
row therefore carries no information about the cell contribution, and we read
it that way rather than as evidence that the cells are dispensable.    Ablat-


                                      54
ing the ventral template stream entirely removes the experience map's input
and is therefore equivalent to the loop-line-only conguration already listed
in Table 11.    What this ablation does not do is separate the origin of the
degradation: removing either readout couples the experience map to dead
reckoning through an interface the cell networks no longer arbitrate, so the
ATE dierence lumps the interface loss together with whatever the cell code
itself contributed, and each row is a single run without a signicance test.



Table 13: Single-module ablation of the bio-inspired spatial networks (Sim(3)-aligned ATE,
RMSE, m; single run). The disabled network is replaced by its dead-reckoning readout;
the loop line (ne-tuned embeddings, τ = 0.94, A-x, with the position pull-back enabled
on KITTI 07) remains active.

      Conguration               Town05   Town03   Town07   Town10HD     KITTI 07

      Full system                18.07    15.31     28.75      14.44       13.94
      w/o grid cells             41.14    22.77     39.65      18.60        13.94
      w/o head-direction cells   41.14    22.54     39.49      18.60        13.94



    Visual Template Economy.              Figure 5(b) shows visual template accu-
mulation across the ve tuned scenarios: the framework grows 91929 tem-
plates depending on scene repetitiveness, versus the ∼5 templates typical
of classical RatSLAM [60].        The densest map is the visually non-repeating
KITTI 07 highway (929 templates over 692 m, ∼1.3 per meter); the CARLA
maps hold 91481, reecting how much of each route is genuinely re-observed.
Growth is monotone (templates are never deleted), and this selective, scene-
adaptive template economy enables ne-grained place discrimination without
unbounded map growth.
    Public Systems as Comparators.                We ran ORB-SLAM3 in monocular,
monocular-inertial and stereo modes on Town03 (Supplementary Section S.7).
The monocular-inertial run produced no complete trajectory and is excluded,
not scored as zero; this is not evidence against ORB-SLAM3:                  monocular
yields 587 poses with 0.26 m Sim(3) ATE on 145205 s, and the same ORB-
SLAM3 binary yields 227 poses with 2.15 m SE(3) ATE on EuRoC MH_01
after header-stamp repair of its record times. Stereo is the only ORB run with
metric scale; its 19.33 m ATE is in the range of 17.31 m (NeuroLocMap) and
17.47 m (EKF+scale). With two views and no IMU against NeuroLocMap's
one view and IMU, this is context, not a ranking, and does not show that
NeuroLocMap outperforms ORB-SLAM3.




                                           55
                        (a) Component Ablation on Town05 (486 m)                                   (b) Visual Template Growth (5 outdoor sequences)
                                                                                                             Town05 (175)
                   50                                      48.3 m                                            Town03 (67)
                                                  44.4 m                                           800       Town07 (263)




                                                                    Accumulated Visual Templates
                                         41.1 m                                                              Town10HD (481)
                   40                                                                                        KITTI07 (929)
                                                                                                             RatSLAM ( 5 templates)
                                                                                                   600
        RMSE (m)



                   30
                                                                                                   400
                   20 18.1 m 20.1 m
                                                                                                   200
                   10
                                                                                                     0
                    0
                           Full    w/o    w/o      EKF      VO                                           0     20       40       60       80     100
                                  loop   scale                                                               Trajectory Progress (% of length)


Figure 5: Component ablation.                       (a) Town05 (486 m) component decomposition, Sim(3)
caliber: full system (EKF+scale+loop, 18.07 m) vs. w/o loop (EKF+scale, 20.10 m), w/o
scale (loop line, 41.14 m), EKF (44.44 m), VO (48.26 m). (b) Visual template growth vs.
trajectory progress for the ve tuned sequences; KITTI 09 is excluded because its template
count is governed by the same gate set but its candidate distribution diers in the way
Section S.3 describes. The black line marks the RatSLAM baseline (∼5 templates [60]).




    Relation to Recent Brain-Inspired SLAM.                                                                                    The closest recent sys-
tem, ORB-NeuroSLAM [36], couples ORB features with 3D grid cells, multi-
layered head-direction cells and an experience map on ten KITTI sequences;
Hybrid-NeuroSLAM [37] feeds a visual-inertial odometry into a bayesian-
attractor cell network for 11 km scenes. Neither instantiates the vestibular-
visual frequency-domain fusion of Section 3.5: our metric scale is an explicit,
gated EKF state re-anchored by Sim(3) on the output trajectory, not an
implicit by-product of the front-end.


4.4. Discussion and Insights
    Performance Summary.                                    Across the ve scenarios of Figure 6, Neu-
roLocMap lies below both baselines everywhere except on Town07, where
EKF+scale is marginally better under both calibers (27.90 against 28.75 m
under Sim(3), 29.21 against 31.51 m under SE(3)), and the gains track the
two error sources rather than the scenes.                                                                    Where the monocular scale er-
ror is large the scale branch does most of the work, which is why Town05
and Town10HD, with Sim(3)-tted scale factors of 1.51 and 1.92, gain the
most, whereas the loop line only pays where revisits are real, so Town05 and
Town03 accept seven links each while Town10HD accepts one that never res
and keeps the EKF+scale result unchanged, and Town07 accepts the same



                                                                          56
seven yet nets a small loss from them (Section 4.6). Six scenarios are too few
for correlation statistics, so we draw none from them.


                       (a) RMSE Comparison (b) Improvement vs EKF (bubble size length) (c) Improvement vs VO




                                             Improvement vs EKF (%)




                                                                                                     Improvement vs VO (%)
                 60      NeuroLocMap                                                                                         80        +68.8%
                         EKF                                          60 +59.3%                                                   +62.6%         +59.7%
                         VO                                                                                                  60
      RMSE (m)




                 40                                                                                                                                   +50.4%
                                                                      40     +34.5%                                                         +42.6%
                                                                                  +29.3%                                     40
                                                                      20               +22.4%
                                                                                            +20.4%
                 20                                                                                                          20
                                                                      0
                 0                                                                                                           0
                      05 03 07 D 07                                        05 03 07 D 07                                          05 03 07 D 07
                    n~ n~ n~ 10H TI~                                     n~ n~ n~ 10H TI~                                       n~ n~ n~ 10H TI~
                 Tow Tow Tow own~ KIT                                 Tow Tow Tow own~ KIT                                   Tow Tow Tow own~ KIT
                            T                                                     T                                                     T


Figure 6: Performance summary across the ve tuned scenarios. (a) RMSE comparison for
NeuroLocMap (full system), EKF+scale, EKF, and VO (Sim(3) caliber). (b) Improvement
vs. EKF (bubble size indicates trajectory length). (c) Improvement vs. monocular VO.



   When Does NeuroLocMap Excel?                                                          Town10HD shows the reach of the
scale branch: the raw EKF settles at a tted scale of 0.65, a 35% error, and
reports 18.61 m (Sim(3)) / 57.38 m (SE(3)), while the scale head brings the
same core to 14.44 / 49.88 m, a gap that a Sim(3) ret would otherwise hide.
Loop links pay only where revisits are genuine, which is why Town03 gains
a further             −0.76 m whereas Town10HD's single admissible link leaves the
estimate unchanged, so nothing changes and the system degrades gracefully
to EKF+scale instead of being hurt. Town05's archived run gains −2.03 m,
but the ve repeats leave the sign of that margin unresolved (Table 11), so it
is not counted as an established gain. KITTI 07 splits the two mechanisms
once more, the loop line carrying the margin while the scale head does not
transfer at all (Supplementary Section S.1); KITTI 09 then removes the
remaining qualication by scoring the loop line with an embedding nothing
was tuned on, where it keeps 6.8 per cent of the shape gain and gives up 0.6
per cent of the rigid one.
   What the gate hands to a decision layer.                                                                                       The gate does not only
close loops, it reports a three-way verdict each frame, and the three cases are
separable in the runs above. A candidate that clears similarity and assembles
the 15-frame persistence streak is accepted, as at frame 1065 of KITTI 07
and frame 1582 of KITTI 09. The frames that clear similarity and are still
not accepted fall back on timing rather than on appearance: of the other 76
on 09, seventy-three never assemble the streak and three assemble it but sit
inside the 300-frame separation, and of the other 151 on 07 the split is 147


                                                                                  57
and four. That second case is what a planner should read as a place that looks
familiar and is not. A frame below similarity produces nothing at all, and on
Town10HD that is every frame, so the system silently stays on EKF+scale.
Because the rst case carries a geometric residual and the second a similarity
margin, a decision layer has two scalars to threshold on rather than one bit,
and the runs give their operating ranges: accepted residuals of 68.4 m on 09
and 66.7 to 68.1 m across its threshold sweep, against 71.8 m on the ne-
tuned 07 run and 34.8 m when the same loop line sits on the true-VIO core,
where the smaller residual reects a core that had drifted less rather than
a better match. A planner could therefore rank an accepted closure by its
residual against the position uncertainty the lter already reports for that
instant, taking a residual that is small on that scale as a trusted re-anchor and
one that is large on it as a weak correction, and read a sustained run of the
second case as evidence that the vehicle is revisiting a place whose geometry
disagrees with memory, which is the condition under which relocalisation
rather than loop closure is the right response.
   The layer that makes such use possible is the record the gate writes, and
it is implemented: every candidate in either sequence leaves one entry with
the same elds, the pooled similarity, the ORB inlier share with its denom-
inator, the geometric residual of the pair, the heading dierence, the frame
separation, the share of patch pairs that agree locally, and a verdict. The
population is small enough to be listed exhaustively, four distinct candidates
on 07 over the whole 0.900.96 sweep and one on 09, and Table 14 lists them.
   The verdict is a rule rather than a judgement: accept i the similarity
clears τ , the persistence streak reaches 15 frames, the heading dierence stays
           ◦
inside 60 , the frame separation exceeds 300, the correction budget admits it,
and the inlier share reaches 0.30, of which the last term is the one geometric
verication adds, and it is the term that separates the two genuine revisits
(0.95 and 0.61) from the three false edges (0.060, 0.065 and 0.068) at a margin
no similarity threshold over the same candidates can reproduce. What stays
unimplemented is the layer above the interface: no policy is evaluated over
the three-way verdict, an accepted closure is not ranked by its residual against
the lter's reported uncertainty, and no relocalisation fallback is triggered by
a sustained run of the second case. The experiments supply the records and
their rates; the planner built on them is out of scope, and the limitations
paragraph below says so.
   What the place memory represents.            The descriptor the gate thresh-
olds is one pooled vector, the mean of the frozen DINOv2-S patch tokens


                                       58
Table 14: Every loop candidate the gate proposes on the two real sequences, one record per
candidate, frames numbered from 1 as in the text. Similarity is the pooled cosine of the
embedding the run used: the ne-tuned 128-d head on 07, the zero-shot DINOv2-S on 09.
Inliers give the ORB share and its denominator under the recipe stated above. Residual is
the ground-truth distance between the two frames; on 09 the closure additionally faces an
oset of 68.4 m against the drifted track, which is a dierent quantity. Local is the share
of the 28 × 37 patch pairs whose cosine exceeds 0.9. The verdict applies the ve-threshold
rule with the 0.30 inlier oor, and the rst-τ column gives the lowest threshold at which
the candidate assembles its persistence streak.

                                                                   Seq                                       Edge                                           First τ                               sim                                        Inliers                                       Res. (m)                    Local

                                                                   KITTI 07                                  1065→7                                               0.94                            0.975                           380/400 (0.95)                                                     1.0               17.2%
                                                                   KITTI 07                                  1043→7                                               0.90                            0.949                           244/400 (0.61)                                                     6.2               3.0%
                                                                   KITTI 07                                  1094→149                                             0.90                            0.942                           26/400 (0.065)                                                    74.0               1.2%
                                                                   KITTI 07                                  1048→2                                               0.92                            0.941                           285/400 (0.71)                                                     4.5               2.7%
                                                                   KITTI 07                                  1101→148                                             0.92                            0.935                           24/400 (0.060)                                                    73.8               1.2%
                                                                   KITTI 07                                  954→189                                              0.90                            0.932                           27/400 (0.068)                                                    116.6              2.8%
                                                                   KITTI 09                                  1582→9                                               0.94                            0.982                           260/400 (0.65)                                                     3.4               11.1%




                                                              D                                                                                                                                                              E
                                                                                                                                                                                                                                              WUXH ?RISDWFKHV > 0.9
                                                                                                                                                                                                                                                                                                                     

                                                                                                                                                                                                                                                                                                                               
                                                                                                                                                                                                      SDWFKURZ




                                                                                                                                                                                                                   
FRVLQHRIURZPHDQWRNHQ




                                                                                                                                                                                                                                                                                                                               
                                                   
                                                                                                                                                                                                                           


                                                                                                                                                                                                                                                                                                                                   SDWFKFRVLQH
                                                                                                                                                                                                                                                                                                                               
                                                                                                                                                                                                                                                                                                                 
                                                                                                                                                                                                                                     IDOVH ?RISDWFKHV > 0.9           
                                                                                                                                                                                                                             

                                                                                                                                                                                                                                                                                                                       
                                                                                                                                                                                                      SDWFKURZ




                                                                                                                                                                                                                           
                                                                                                                                                                                                                                                                                                                               
                                                   
                                                                        VN\URRIOLQH                                                                             URDG
                                                                                                                                                                                                                                                                                                                           
                                                                                                                                                                                                                                                                                             
                                                                                     SDWFKURZ WRSRIIUDPH ERWWRP

                                                                                                                                  WUXHUHYLVLW                                  QHDUUHYLVLWP                 IDOVHHGJHP
                                                                                                                                  WUXHUHYLVLWKHOGRXW            IDOVHHGJHP


Figure 7: Where a loop candidate's similarity comes from. (a) Cosine of the row-mean
patch token against patch row, row 0 at the top of the frame and row 27 at the bottom;
shading marks the sky/rooine and road bands. (b) The full 28 × 37 patch cosine map for
one true and one false edge on a shared colour scale, with the share of patch pairs above
a cosine of 0.9 given in each title.




                                                                                                                                                                                                     59
over a 28 × 37 grid, so what that average retains is a fair question about the
memory rather than about the encoder. Both sequences answer it, because
the patch tokens of every candidate are recoverable and the agreement can
be measured patch by patch (Figure 7). A genuine revisit agrees locally as
well as globally: 17.2 per cent of the patch pairs exceed a cosine of 0.9 on
07's true edge and 11.1 per cent on 09's held-out edge, against 1.2 to 3.0 per
cent for the three false edges and the two near-revisits. The vertical prole
says where the dierence sits. A false edge still agrees on the road and fore-
ground rows, where the scene is low-texture and the same tarmac lls both
frames, and disagrees on the facade rows, 0.79 to 0.87 against 0.95 and above
on a true revisit; the pooled cosine averages the two together, which is the
mechanism behind the 0.03 margin the sweep nds so narrow.           What the
memory therefore represents is a coarse scene summary whose similarity is
carried partly by bands that carry little place information, and the geometric
check supplies the part the average loses. The concentration statistic is not a
substitute for that check: on the same candidates it separates an exact revisit
from everything else, but it also rejects both near-revisits, at 2.7 and 3.0 per
cent although they sit 4.5 and 6.2 m from the query and both improve the
trajectory, so a gate built on it would buy precision by discarding the only
benecial closures this sequence oers. The claim is about the representation
the deployed pipeline uses, not about what the encoder could be trained to
represent.
   A worked decision episode.        The single acceptance on KITTI 09 is a
useful test of whether the records above amount to a decision, because the
sequence is held out and the gate res once. Read as a brain-inspired chain
rather than as a loop-closure event, it has four stages:     the current belief
recognises a familiar place, the experience map recalls a route through it,
the gate checks the recall against the current belief, and the accepted recall
determines whether to re-anchor. The rst two stages are representation; the
last two are decision.
   At frame 1582 the grid/head-direction state supplies the current pose
belief, and the visual template returns frame 9 as a candidate with a pooled
similarity of 0.982.   The experience map is what makes this more than an
image match: it supplies the place together with the local transition around it,
so the candidate arrives as a remembered path rather than a single landmark.
That is what makes the map episodic and gives the decision layer more than
a similarity score.




                                      60
   The gate then performs the reality check. It compares the recalled place
with the current belief through the pooled similarity, the ORB inlier share,
the geometric residual, the heading dierence and the persistence streak, and
it writes the outcome as a verdict. On this candidate the share is 260/400,
the residual is 3.4 m, and the closure faces an oset of 68.4 m against the
drifted track. The accept is not a hidden policy: it is the ve-threshold rule
above, and the record preserves its terms. What the decision layer receives
is therefore a justied accept, with the scalars needed to rank it, rather than
a loop edge.
   The fourth stage is the action. Because the verdict is accept, the pull-back
re-anchors the tail on the remembered place; the 68.4 m oset is removed
and the shape-only error moves from 40.13 to 37.40 m. Had the same record
carried a reject, the decision would have been to keep dead reckoning and,
on a sustained run of such records, to request relocalisation rather than
force the edge. This is a worked example of the interface, not a user study
or a claim that a driver or planner benets; the layer above the interface
remains unimplemented, as the previous paragraph says. What it establishes
is narrower but sucient for the knowledge-system claim: the knowledge the
map stores is enough to support an auditable decision, and the decision is
visible in the record rather than reconstructed after the fact.


4.5. Closed-Loop Re-anchoring Benchmark
   The four town sequences and KITTI 07 each contain only a handful of
accepted loops, so they cannot isolate the re-anchoring operator of Section 3.8.
We therefore add a closed-loop benchmark.        The route crosses previously
traversed road segments after widely separated times, is logged at 20 Hz with
the same 12 km/h speed command and sensor suite as the main sequences,
and runs in an empty town with no background trac. Any drift measured
there comes from the loop machinery, not from interactions with other agents.
The realized average over the 10000 frames is 6.3 km/h. The same lter, gates
and correction budget are used (Town01 turnaround route, 881 m over 500 s,
10000 frames, 36 accepted loop-closure events). We report the terminal drift
under the anchored full-Sim(3) caliber, i.e. the residual global error left after
the best similarity alignment, which is the error the loop machinery is meant
to remove.
   With the EKF core alone the accumulated drift reaches 842.54 m. Noth-
ing in the lter observes a revisit, so every metre of scale and heading error




                                       61
accumulated between the two passes survives to the end of the route.        Re-
anchoring the experience map under the gates of Section 3.8 cuts the terminal
drift to 55.92 m (Table 15), a 15× recovery, with the same correction budget
and no change to the lter. The benchmark supports the design argument
of Section 3.8. The loop line earns its complexity on routes whose revisits
are far apart in time, where lter-only fusion cannot bound the drift be-
cause the information arrives too late to be used as an observation. Errors
are read at the terminal frame, 30 frames after the last accepted loop event
(frame 9970).   The point discontinuity at a correction instant (566.9 m at
that frame) is a re-anchoring transient and is excluded from the reported
drift. At every 1000-frame mark the re-anchored trajectory stays bounded
(15151 m), while EKF-only drift grows from 6.5 m to 842.54 m over the
same route.
   The benchmark was repeated six times under the same protocol, with
the start pose xed and only the background trac re-seeded, so that the
archived run can be read against run-to-run variation rather than on its
own. The realised routes are 843883 m and admit 2848 loop events apiece
(the archived run: 881 m, 36 events).      Over the six repeats the EKF core
accumulates 765.84 ± 24.57 m of terminal drift (731.49796.42) and the loop
line 15.23±23.11 m (median 6.69, range 3.0462.27), a recovery factor of 11.7
to 257.0× with a median of 115×. The loop line is lower than the core in all
six repeats, and a one-sided Wilcoxon signed-rank test on the paired terminal
errors returns p = 0.016, the smallest value that six pairs can produce. The
paired dierence itself has a median of −765.40 m (bootstrap 95% CI −783.6
to −702.9 m) and is 17 times its own standard deviation; against EKF+scale
the same test returns the same p with a median dierence of −760.4 m (CI
−852.4 to −695.2 m).     The p value is therefore the weakest way to state
the separation, since the worst repeat of the loop line, 62.27 m, is still an
order of magnitude below the best repeat of either lter,      725.61 m. The
archived 55.92 m lies inside that range, and because its core drift of 842.54 m
exceeds every repeat, its 15× factor is the smallest of the seven pairings
observed: the tabulated result is a conservative instance of the conguration
rather than its best case. The spread sits almost entirely in the loop line, the
core varying with a coecient of variation of 3.2% while the loop line varies
by a factor of twenty; the worst repeat is also the one whose opening 400
frames contain three collision resets, which the skip-400 evaluation window
removes from scoring but cannot undo in the state carried into it, so the
six-run median is the more representative gure.      Re-collecting that worst


                                      62
repeat with the identical seed and route reproduces the lter core (734.3 m
against   731.5 m) but not the loop line (9.85 m against 62.27 m), so the
outlier belongs to that acquisition rather than to the conguration. Disabling
the re-anchoring operator of Section 3.8 while keeping the drift eld leaves
371.40 ± 303.60 m on the same six runs, so the closure operator rather than
the eld carries the recovery; the per-run values of both benchmark sets are
listed in Supplementary Section S.5.
    Does the manoeuvre or the revisit do the work?                                A length-matched
one-way control separates the two. Started from the same pose and driven
along the same road without the lane ip, it covers 749 m in 6000 frames
and never re-encounters ground it has already seen; there the EKF core
ends at 620.4 m, EKF+scale at 568.9 m and the loop line at 308.0 m, that
is 41% drift against the 1.75% averaged over the closed-loop repeats. The
loop machinery therefore still trims the drift when no revisit exists, since
re-anchoring also removes the accumulated error of the stretches it has just
traversed, but it no longer approaches the single-digit residual of a genuine
re-visit: the factor of forty-six between 308.0 m and the 6.69 m median is the
measured contribution of the revisit itself, and the turnaround manoeuvre
contributes none of it.


Table 15: Closed-loop re-anchoring benchmark on the Town01 turnaround, anchored full-
Sim(3) caliber, drift read at the terminal frame with the re-anchoring transient excluded.
Upper block: six repeats under the same route, start pose and gate set, with only the back-
ground trac re-seeded (843883 m and 10000 frames each). Lower block: the archived
881 m, 500 s, 10000-frame run, which is not one of the six; its envelope row is the range
of terminal drift read at each 1000-frame mark.

   Quantity                                                  EKF core                  Loop line

   Six repeats, seeds 41014106
   Terminal drift, mean ± sd (m)                          765.84 ± 24.57             15.23 ± 23.11
   Terminal drift, median (minmax) (m)              771.7 (731.49796.42)        6.69 (3.0462.27)
   Recovery factor, median (minmax)                               115× (11.7257.0)
   Archived run, not one of the six
   Terminal drift (m)                                          842.54                     55.92
   Drift envelope at 1000-frame marks (m)                   6.5842.54                   15151
   Recovery factor at the terminal frame                                    15×
      The archived run, whose core drift exceeds every repeat, is the least favourable of the seven pair-
      ings. Paired median dierence −765.40 m (bootstrap 95% CI −783.6 to −702.9 m), one-sided
      Wilcoxon p = 0.016; the paired dierence is 17 times its own standard deviation. Recovery
      factors use the unrounded terminal errors, so the 3.04 m entry corresponds to 257.0× rather
      than the 256.7× obtained from the printed value.



                                                   63
4.6. Failure Case Analysis
   Town07: Loop Adds Error.            Town07 is the one scenario where the
full system (28.75 m Sim(3) / 31.51 m SE(3)) is marginally    worse than
EKF+scale (27.90/29.21 m): the seven links it accepts contribute +0.85 m
in net. The route is a low-texture suburban loop whose revisits are visually
ambiguous; the embedding similarities of its accepted links sit close to the
τ = 0.94 gate, so a re-anchoring can pull a segment toward a slightly wrong
map pose and the later links cannot undo it. The persistence gate (15 frames)
                          ◦
and orientation gate (60 ) lter most such events elsewhere, but Town07
shows the residual false-positive risk of embedding-only loop verication. A
geometric consistency check on accepted loops is the natural remedy and is
left for future work.
   KITTI 07: Zero-Shot Scale-Head Failure.            The scale head, trained
once on CARLA, predicts scale corrections in the wrong direction on real
KITTI imagery (predicting s ≈ 0.3 where the route requires ≈ 1.8; Supple-
mentary Section S.1). Replaying the lter with the head driving the scale
state degrades the true-VIO EKF baseline, the variant carrying no depth
prior, from 17.44 m to 23.13 m under the Sim(3) caliber. The conguration
entered in Table 11 is a dierent object, since it keeps the depth-median scale
initialisation and never lets the learned head write, and it reaches 17.35 m.
The two readings agree in direction, and that is why the full-system KITTI
result deliberately runs without the head.    This is the clearest evidence in
the paper of the sim-to-real gap for the learned scale branch; the loop line,
whose embeddings do transfer, carries the KITTI result instead.
   Town10HD: Inert Loop.          With a single admitted link whose correction
leaves the estimate unchanged, the full system equals EKF+scale bit-for-bit
(14.44 m). This is by design (the gates prefer silence to a wrong re-anchor),
and it bounds the downside of the loop machinery on open layouts.
   Fixed Gravity and Frozen Biases.
                       2
                                            Because the gravity magnitude
is held at   9.81   m/s and both biases are frozen after the static start-up
window, the residual error model has two unmodelled terms: a slowly varying
acceleration bias and a mis-specied gravity magnitude. Neither is estimated
online by design: the lter keeps its ten states, and the static start is the
only calibration step.    The observable consequence is a velocity oset that
the position branch sees only at its 30-frame re-anchoring horizon, where it is
bounded by the 13.82 gate; within a sequence the oset therefore manifests
as a slowly growing along-track error rather than as an instability, and the
gate prefers to reject the branch than to inject a biased correction. This is


                                       64
the cost we accept for a xed-dimension state, and it is the reason the paper
reports the pure-IMU dead-reckoning copy as a diagnostic rather than as a
competing method.


4.7. Input-Output Visualization
               Figure 8 shows what the loop line does on the KITTI 07 highway sequence
(1101 frames, 692 m). The frames on the left come from the sequence, and
the IMU trace beside them is the recorded 10 Hz stream the fusion core
consumes, so the run is fed the sensor the vehicle carried.                                                                                      The trajectory
panel aligns the output to ground truth under the ocial 7-DoF metric, and
the map panel is the graph the run builds: 949 nodes over 692 m, with the
single edge the gate accepted drawn as a dashed link. On real imagery the
embedding-based place recogniser still matches re-visited stretches of road,
and that match is what carries the KITTI result.


                                (a) Input: RGB images + IMU                                                        (b) Trajectory, 7-DoF aligned
                                                                                                             RMSE: NLM 13.81 / EKF 17.35 / VO 27.84 m
                       Frame 110                  Frame 330                                                                                      Ground Truth
                                                                                                    150
                                                                                                                                                 NeuroLocMap
                                                                                                    100                                          Start
                                                                                                Y (m)




                       Frame 551                  Frame 771                                                                                      End
                                                                                                        50
                                                                                                        0
                                                                                                                   50       0         50         100      150
                                                                                                                             X (m)
                                (c) IMU Data, 10 Hz, 692 m                                                   (d) Experience Map, 949 nodes, 1 loop
                       11                              Accel norm 0.6                               200                                                Loop edge
                                                       Gyro Z
 Acceleration (m/s2)




                                                                     Angular Vel (rad/s)




                                                                  0.4
                                                                                                    150
                       10                                         0.2
                                                                                                Y (m)




                                                                  0.0                               100
                       9                                            0.2                                 50
                       8                                            0.4
                                                                    0.6                                 0
                            0      20   40   60      80 100 120                                               50        0       50         100     150       200
                                         Time (s)                                                                                    X (m)

Figure 8: Input-output visualization for the KITTI 07 highway sequence (692 m, 1101
frames).                        (a) Representative RGB frames with the heading readout overlaid.                                                                (b) Out-
put trajectory against ground truth under the ocial 7-DoF alignment (RMSE 13.94 m,
against 17.35 m for the EKF and 27.84 m for VO). (c) Recorded IMU stream at 10 Hz.
(d) Experience map the run builds, with 949 nodes and the single accepted loop edge.



               Gate Sensitivity on the Real Sequence.                                                               The threshold τ = 0.94 was
xed by an A/B across the ve tuned sequences of Table 11, KITTI 07 among


                                                                                           65
them, so the real-sequence result is not an out-of-sample test of that constant
and we do not present it as one; the one out-of-sample test is KITTI 09, which
entered no sweep and is reported separately. What the sweep below adds is
the price of the choice, and the price of the verication that removes it.
Without geometric verication the working point is narrow on this sequence.
At τ   = 0.92 three candidates clear the gate instead of one, two of them
match the wrong stretch of road, and the shape-only error rises from 13.94 m
to 20.24 m; at τ   = 0.90 the same three re and give 20.82 m; at τ = 0.96
no candidate clears and the system falls back on its own drift at 17.51 m,
marginally behind the EKF core at 17.35 m. What keeps it narrow is the
embedding-only acceptance rule: a similarity margin of about 0.03 separates
the true revisit from the nearest false one, so a constant tuned across ve
sequences sits within one step of both failure modes. Placing every accepted
edge by its geometric residual against ground truth makes the failure concrete:
the edge the main run takes closes to 1.0 m, the two the lower threshold
admits close to 73.8 m and 116.6 m, and their similarity scores fall only
0.04 below the true one (Figure 9). The verication this section previously
left to future work is now implemented and swept over the same thresholds.
Matching ORB features between the two frames of each pair (3000 features
per frame, 400 strongest matches, cross-checked, 3-pixel RANSAC threshold)
retains 380 of 400 matches on the true edge (95.0 per cent), 285 on the
borderline one (71.3 per cent), and 24 and 27 (6.0 and 6.8 per cent) on the
two false ones.    Gating the accepted candidates on the inlier ratio with a
0.30 oor leaves exactly one edge at every threshold: at τ = 0.92 it removes
the two false edges and keeps 1048 → 2, a genuine near-revisit of the start
that closes to 4.5 m, taking the shape-only error from 20.24 m to 15.67 m;
at τ   = 0.90 it removes all three and keeps 1043 → 7, another start-region
revisit, taking 20.82 m to 15.60 m; at τ = 0.94 it changes nothing, because
the main run's single edge is the true one already. The gate therefore does
not so much widen the choice of τ as make it safe: every threshold in 0.90
0.94 now lands within 1.8 m of the working point and 1.81.9 m below the
no-loop fallback, where without the gate the same interval spans 13.94 to
20.82 m. What the gate does not do is recover the loop's own contribution
at the lower thresholds, because the edges it keeps there are dierent revisits
rather than the one the working point takes; that residue is a property of
which revisit the embedding proposes, not of the verication.
   Comparison with Classical VIO/SLAM Baselines.               To situate Neu-
roLocMap beyond the internal EKF/VO baselines, Table 17 compares it with


                                      66
                       0.98   both tests pass
Embedding similarity




                       0.97
                                                1065 → 7

                       0.96


                       0.95

                               τ = 0.94
                                                                       1048 → 2
                       0.94
                                                                                                             1101 → 148
                                                                                                     954 → 189
                       0.93                                                       10 m

                                          100                                 101                            102
                                                           Geometric residual against ground truth (m)



   Figure 9: The four loop edges the gate accepts across the sweep on KITTI 07, placed by
   embedding similarity against geometric residual to ground truth. The edge the main run
   accepts (1065 → 7, green) closes to 1.0 m; the two a lower threshold admits (1101 → 148
   and 954 → 189, red) close to 73.8 m and 116.6 m and cannot be revisits of the same place,
  yet their similarity sits only 0.04 below the true edge. One borderline match (1048 → 2,
   orange) closes to 4.5 m and is a genuine near-revisit of the start rather than a false one.
  The shaded corner marks the region a 0.94 gate and a 10 m geometric check would both
   admit.




  Table 16: Loop-gate sweep on KITTI 07, with and without geometric verication. The
   similarity threshold is the only varied parameter in the similarity column; every other
   setting is the value xed by the ve-sequence A/B of Table 11. Candidates are the distinct
   candidate events that assemble the persistence streak after the arc and gap rules; accepted
   are those among them that also clear the orientation gate, the 300-frame separation and
   the budget; the gate-on column additionally requires an ORB inlier ratio of at least 0.30
   on the matched pair. Track lengths under the gate are 897.4, 880.0, 950.1 and 895.5 m for
   the four thresholds in order, against 897.4, 880.0, 979.2 and 969.2 m without it.

                                                                       Gate o                  Gate on

                                     τ      Candidates         Accepted    Sim(3) (m)    Accepted   Sim(3) (m)

                                   0.96             0              0          17.51         0            17.51
                                   0.94             1              1          13.94         1            13.94
                                   0.92             3              3          20.24         1            15.67
                                   0.90             3              3          20.82         1            15.60




                                                                            67
published visual, visual-inertial, and SLAM systems using the ocial KITTI
odometry metric, the relative trajectory error (RTE): the mean per-frame
translation drift over 100800 m subsequences, in % of traversed distance
(a per-frame odometry metric, distinct from the terminal/length drift rate
reported in Table 11). Published values are the KITTI odometry benchmark
gures reported by each system; our values are measured on sequence 07
under two protocols.
   Every stereo entry sits below 1.2% RTE. Stereo geometry xes the scale,
and the one monocular entry is a learned depth network with metric output.
NeuroLocMap is monocular plus IMU with no external scale reference, and
Supplementary Section S.1 shows that the global scale is not recoverable
from motion on real KITTI imagery. Its raw RTE is 32.3%, below the EKF
core's 40.4%, yet neither gure is comparable with the scale-consistent entries,
because both tracks carry the residual global oset, spanning 1.10× and
1.24× the GT length. A 7-DoF Sim(3) alignment leaves the full system at
32.4%, still far above the published gures, while dropping the 50 largest
per-frame errors brings it to 29.9%. What remains is systematic per-frame
scale drift, the projection onto each frame of the same unrecoverable global
scale (Supplementary Section S.1). That property belongs to the up-to-scale
VIO core, not to the loop-closure and scale-recovery layer this paper adds.
NeuroLocMap is best read as such a layer, not as a per-frame competitor to
stereo systems.
   Comparison with Learning-Based Methods.                     Numbers    from
DROID-SLAM [61],       TartanVO [62] and DeepVO [63] do not compare
cleanly with ours.   They are trained on large datasets and scored by the
KITTI subsegment drift rate, while we report terminal/length drift. Even
so, on sequence 07 DeepVO reports 3.91% and TartanVO 4.32% subsegment
drift, while our terminal-over-length drift is 1.1%; the two are dierent
quantities and we do not read the ordering as a win. Our learned parts are
trained in simulation and, apart from the KITTI 07 in-sample embedding
row, deployed without domain retraining. DROID-SLAM is more accurate
still, at 45 FPS against our 3976 FPS on a CPU. We give up accuracy on
hard sequences to keep a ten-state lter that can be read cell by cell and
shipped without per-domain adaptation.
   We target a dierent design point.      Our system is meant for platforms
with little compute, where a learned pipeline cannot be trained or tuned
per site.   Where accuracy matters more than footprint, the learning-based
methods remain the better choice.


                                      68
Table 17: Comparison with published baselines on the KITTI odometry benchmark. RTE:
relative trajectory error (% of traversed distance); ATE: 7-DoF Sim(3)-aligned RMSE on
sequence 07 (m).

 Method                         Sensors         RTE raw (%)       RTE aligned (%)       ATE (m)

 SOFT2 [64]                     stereo                                  0.53               
 SOFT-SLAM [65]                 stereo                                  0.65               
 VINS-Fusion [66]               stereo+IMU                              1.09               
 ORB-SLAM2 [67]                 stereo                                  1.15               
 MonoDepth2 [68]                monocular                               12.59              

 NeuroLocMap (EKF core)         mono+IMU              40.4               38.0             17.35
 NeuroLocMap (full)             mono+IMU              32.3               32.4            13.94
    Published RTE: KITTI odometry benchmark values as reported by each system; stereo systems
    are intrinsically scale-consistent, and MonoDepth2 (a learned depth network with metric output)
    is the only purely monocular entry.
    SOFT2 is the current top entry on the ocial KITTI odometry leaderboard; its 0.53% submission
    uses recalibrated camera parameters.
    NeuroLocMap RTE on sequence 07 is given under two protocols, raw (unaligned) and after 7-DoF
    Sim(3) alignment; the published entries are scored under the ocial benchmark protocol, which
    is an aligned caliber, so their raw column does not apply. ATE: Sim(3)-aligned RMSE. RTE
    magnitudes are not directly comparable across the two blocks: the published entries are scale-
    consistent (stereo or metric depth), whereas NeuroLocMap is monocular+IMU with no external
    scale reference.


   Limitations and Future Work.                     Four limits remain. The scale head
transfers zero-shot inside simulation but not to real imagery (Supplementary
Section S.1). Closing that gap with scale supervision from on-vehicle sensors
is the main open item. The 4-DoF state suits ground vehicles and excludes
aggressive aerial manoeuvres. Template creation is not selective enough on
visually non-repeating scenes, where KITTI 07 reaches 929 templates, and
the geometric check that now backs loop acceptance is swept on one real
sequence only, so its inlier oor of 0.30 is a xed constant rather than a
calibrated one. All results come from one simulator and two real sequences
and from one global gate set whose sensitivity has been swept on one of
the two real sequences only.             The town comparisons are single runs, with
repeats on two of the four towns and on the closed-loop benchmark only, so
the signicance tests cover the six closed-loop pairs and not the towns, and
the external pairing on the towns is limited to ORB-SLAM3 stereo on one
archived Town03 route, not a four-town comparison. There the embedding-
only rule is narrow, a 0.02 shift in τ either admitting false loops or silencing
the gate, and the geometric check removes that sensitivity over 0.900.94
(Table 16) but was itself measured on that one route; on the second, held-out



                                               69
sequence the same sweep moves the error by 0.31 m across 0.920.96, which
is a plateau rather than a cli but was measured on one route holding one
accepted event, so it says the constant is not fragile there rather than that
it is safe everywhere. The real-world loop evidence is correspondingly thin
at the level of events rather than sequences: the two real drives contribute
two accepted closures between them, one per drive, and both are returns
to the start region rather than mid-route revisits, so nothing here measures
whether a revisit that does not end at the origin would be admitted. Under
the rigid caliber the loop correction also carries its scale change into the
pose it pulls back, which is why the 09 conguration with the constraint
switched o (56.89 m) sits 0.53 m below the one that res (57.42 m): the
shape gain and the small rigid-caliber decit come from the same pull, and
a gate that only improved shape would have to leave the scale of the anchor
untouched. The graph carries yaw but neither pitch nor roll, so the correction
has no rollpitch coupling and inherits the 4-DoF restriction of the state. The
admitted-versus-suppressed replay that this section previously owed is now
run on the legacy 07 core, where it separates the gate's share from 4.6 to
5.2 m in shape; carrying the same replay onto the true-VIO pairing, so that
the 4.39 m the loop line spends there is split between the gate, the scale the
pull-back carries, and the pose-graph solve, remains open, as does pricing
the gates against the nal error on the second real sequence.



5. Conclusion
   We presented NeuroLocMap,         a 4-DoF framework built on a xed-
dimension ten-state EKF whose claim is not a benchmark margin but a
structure in which each operation stays readable: perception separates ap-
pearance from motion, memory holds the map, recall proposes a candidate,
and revision pulls the estimate back where the map says the place has been
seen.   The four operators occupy nameable positions in the state vector,
every loop decision leaves a record with the same elds, and every change
in accuracy in the ablations reported here is attributable to one module.
Accuracy is held at a comparable level: on four CARLA towns and over the
legacy KITTI 07 core the single state stays below the lter core in all ve
scenarios under the shape-only caliber, while the same loop line over the
public true-VIO core of 07 returns 21.83 m against 17.44 m and therefore
trails that baseline by 25.2%; on a held-out KITTI 09 the untuned loop line
nds the one genuine revisit and cuts the shape-only error by 6.8% against



                                      70
a public pipeline that was not built from ours; and on the closed-loop
benchmark the experience map it maintains cuts terminal drift from a mean
765.84 ± 24.57 m to a median of 6.69 m, lower in all six pairs.
   What the evaluation leaves uncovered denes the work ahead. The ev-
idence comes from self-collected CARLA data and two real sequences, one
of which was held out end to end, the 4-DoF state excludes aerial platforms
by construction, the scale head's sim-to-real gap is the weakest link in the
metric chain  a per-domain calibration absorbs its global bias but not its
per-frame component, and even a perfect scale would take only about 15%
o the rigid-caliber error (Supplementary Section S.1b)  and the node-level
relaxation remains a reference formulation that the reported runs do not ex-
ecute, so closing these gaps calls for a 6-DoF state, paired real and simulated
data that expose the scale gap directly, and a neuromorphic implementation
of the attractor dynamics.



Acknowledgements
   This work was partially supported by the Key Project of Xiangjiang Lab-
oratory (No. 25XJ02003), the Research on a New Generation of Brain-like
Intelligent Computing Framework Based on Ultra-large-scale Real Neural
Systems (No. 24XJJCYJ01001), and the Digital Intelligence + Interdisci-
plinary Research Project of Hunan University of Technology and Business
(No. 2023SZJ19).



Code availability
   The NeuroLocMap code is available at https://github.com/OpenHUT
B/carla-pedestrians.         The development branch that carries the repeat
scripts and the updated table-by-table reproduction map is https://gith
ub.com/82540295/carla-pedestrians/tree/polish/pre-submission.

Declaration of competing interest
   The authors declare that they have no known competing nancial inter-
ests or personal relationships that could have appeared to inuence the work
reported in this paper.




                                      71
CRediT authorship contribution statement
  Haidong Wang        : Conceptualization, Methodology, Supervision, Writing
                  Rongbo Yang
 review & editing.                    :   Methodology, Software, Validation,
                      Caixia Ning
Writing  review & editing.                : Software, Validation.   Yang Gao:
                      Xiangyu Liu
Writing  review & editing.                  : Writing  review & editing.



Data availability
   The CARLA datasets were collected with the open-source CARLA simu-
lator (v0.9.16) using the collection code in the repository; the KITTI odom-
etry benchmark is publicly available at  https://www.cvlibs.net/dat
asets/kitti/. The repository at https://github.com/OpenHUTB/ca
rla-pedestrians hosts the collection and evaluation code, the trained
weights (pr_head.pt, pr_scale_head.pt), and a table-by-table script map
(neuro/kbs/REPRODUCE.md) that ties every number in this paper to the script
that produced it, including the planarity table (src/terrain_stats.py)
and the observation-free drift bound (src/imu_dead_reckoning.py, output
imu_dr.json). The intermediate products needed to recompute the tables
(per sequence the ground truth, the EKF and VO outputs, the loop-line
trajectories, and the Town01 turnaround route with its loop-event log) are
distributed as an asset bundle of about 1.2 GB including the raw frames,
or about 210 MB with the frames stripped, available from the correspond-
ing author on reasonable request and not tracked in the repository to keep
the clone small; this bundle is sucient to recompute the EKF and VO
columns of Table 11 and the whole closed-loop benchmark, and it carries
in particular datasets/Repeats_20261205, the six closed-loop repeats, the
ve Town05 repeats and the two controls of Supplementary Section S.5, each
with its acquisition control le, ground truth, EKF and EKF+scale poses,
experience-map trajectories and depth-scale observations.     The two KITTI
entries of the loop-line and full-system columns come from later ne-tuned
and true-VIO-core runs of the same pipeline, whose trajectory directories are
not in the bundle; the script map marks those cells as carried rather than
recomputed, and the directories are supplied together with the raw frames
on request.




                                     72
Declaration of generative AI and AI-assisted technologies in the
writing process
   During the preparation of this work the authors used a large language
model assistant for language editing, for checking that the numbers quoted
in the text agree with the tables, and for verifying that bibliography entries
are complete. The assistant did not generate scientic content, experimental
results, gures, or citations. After using this tool, the authors reviewed and
edited the content as needed and take full responsibility for the content of
the publication.



References
 [1] C.    Cadena,   L.    Carlone,    H.    Carrillo,      Y.    Latif,      D.   Scaramuzza,
    J. Neira,     I. Reid,   J. J. Leonard,         Past,   present,       and future of si-
    multaneous localization and mapping:               Toward the robust-perception
    age,    IEEE     Transactions      on    Robotics       32    (6)    (2016)     13091332.
    doi:10.1109/TRO.2016.2624754.


 [2] M. R. U. Saputra, A. Markham, N. Trigoni, Visual slam and structure
    from motion in dynamic environments: A survey, ACM Computing Sur-
    veys 51 (2) (2018) 136. doi:10.1145/3177853.


 [3] K. J. Jeery, A. Jovalekic, M. Verriotis, R. Hayman, Navigating in a
    three-dimensional world, Behavioral and Brain Sciences 36 (5) (2013)
    523543. doi:10.1017/S0140525X12002476.


 [4] T. Hafting, M. Fyhn, S. Molden, M.-B. Moser, E. I. Moser, Microstruc-
    ture of a spatial map in the entorhinal cortex, Nature 436 (7052) (2005)
    801806. doi:10.1038/nature03721.


 [5] J. S. Taube, R. U. Muller, J. B. Ranck, Head-direction cells recorded
    from    the   postsubiculum       in   freely   moving       rats.   i.   description   and
    quantitative analysis, Journal of Neuroscience 10 (2) (1990) 420435.
    doi:10.1523/JNEUROSCI.10-02-00420.1990.


 [6] A. Finkelstein,      D. Derdikman,        A. Rubin,         J. N. Foerster,       L. Las,
    N. Ulanovsky, Three-dimensional head-direction coding in the bat brain,
    Nature 517 (7533) (2015) 159164. doi:10.1038/nature14031.




                                            73
 [7] T. Solstad,    C. N. Boccara,            E. Krop,       M.-B. Moser,     E. I. Moser,
    Representation of geometric borders in the entorhinal cortex, Science
    322 (5909) (2008) 18651868. doi:10.1126/science.1166466.


 [8] M. J. Milford,       G. F. Wyeth,          D. Prasser,      Ratslam:      A hippocam-
    pal    model    for   simultaneous        localization     and    mapping,       IEEE   In-
    ternational     Conference         on   Robotics    and    Automation       (2004)    403
    408doi:10.1109/ROBOT.2004.1307183.


 [9] M. Milford, G. Wyeth, Persistent navigation and mapping using a bi-
    ologically inspired slam system, The International Journal of Robotics
    Research 29 (9) (2010) 11311153. doi:10.1177/0278364909340592.


[10] R. Mur-Artal, J. M. M. Montiel, J. D. Tardos, Orb-slam: A versatile
    and accurate monocular slam system, IEEE Transactions on Robotics
    31 (5) (2015) 11471163. doi:10.1109/TRO.2015.2463671.


[11] J. Engel, T. Schöps, D. Cremers, Lsd-slam: Large-scale direct monocular
    slam, in: European Conference on Computer Vision, Springer, 2014, pp.
    834849. doi:10.1007/978-3-319-10605-2_54.


[12] J. Engel, V. Koltun, D. Cremers, Direct sparse odometry, IEEE Trans-
    actions on Pattern Analysis and Machine Intelligence 40 (3) (2018) 611
    625. doi:10.1109/TPAMI.2017.2658577.


[13] M.    Cummins,         P.    Newman,           FAB-MAP:         Probabilistic    localiza-
    tion    and     mapping       in    the    space     of    appearance,       The     Inter-
    national      Journal    of   Robotics          Research    27    (6)   (2008)    647665.
    doi:10.1177/0278364908090961.


[14] R. Arandjelovic, P. Gronat, A. Torii, T. Pajdla, J. Sivic, NetVLAD:
    CNN architecture for weakly supervised place recognition, in: Proceed-
    ings of the IEEE conference on computer vision and pattern recognition,
    2016, pp. 52975307. doi:10.1109/CVPR.2016.572.


[15] Q. Wu, L. Li, H. Zhu, P. Yao, X. Wu, Y. Cui, W. Zhu, Y. Wu,
    Parameter-ecient image-to-video transfer learning for long-term vi-
    sual place recognition, Knowledge-Based Systems 333 (2026) 115021.
    doi:10.1016/j.knosys.2025.115021.




                                               74
[16] Y.    Shen,   S.   Zhou,    J.   Fu,        R.   Wang,    S.    Chen,    N.   Zheng,
    StructVPR++: Distill structural and semantic knowledge with weight-
    ing samples for visual place recognition, IEEE Transactions on Pat-
    tern    Analysis    and   Machine   Intelligence      47   (8)   (2025)   63386351.
    doi:10.1109/TPAMI.2025.3556859.


[17] L. Wang, C. Lan, B. Wu, Z. Wei, T. Gao, H. Yu, High-level adap-
    tive feature enhancement and attention mask-guided aggregation for vi-
    sual place recognition, Knowledge-Based Systems 336 (2026) 115285.
    doi:10.1016/j.knosys.2026.115285.


[18] A. I. Mourikis, S. I. Roumeliotis, A multi-state constraint kalman l-
    ter for vision-aided inertial navigation, in: Proceedings 2007 IEEE In-
    ternational Conference on Robotics and Automation, IEEE, 2007, pp.
    35653572. doi:10.1109/ROBOT.2007.364024.


[19] T. Qin, P. Li, S. Shen, VINS-Mono: A robust and versatile monocular
    visual-inertial state estimator, IEEE Transactions on Robotics 34 (4)
    (2018) 10041020. doi:10.1109/TRO.2018.2853729.


[20] R. Mahony, T. Hamel, J. Pimlin, Nonlinear complementary lters on
    the special orthogonal group, IEEE Transactions on Automatic Control
    53 (2008) 12031218. doi:10.1109/TAC.2008.923738.


[21] S. O. H. Madgwick, A. J. L. Harrison, R. Vaidyanathan, Estima-
    tion of imu and marg orientation using a gradient descent algorithm,
    IEEE International Conference on Rehabilitation Robotics (2011) 1
    7doi:10.1109/ICORR.2011.5975346.


[22] D. E. Angelaki, K. E. Cullen, Vestibular system: the many facets of a
    multimodal sense, Annual Review of Neuroscience 31 (2008) 125150.
    doi:10.1146/annurev.neuro.31.060407.125555.


[23] K. E. Cullen, The vestibular system: multimodal integration and en-
    coding of self-motion for motor control, Trends in Neurosciences 35 (3)
    (2012) 185196. doi:10.1016/j.tins.2011.12.001.


[24] J. Niu, et al., ESVO2:       Direct visual-inertial odometry with stereo
    event cameras, IEEE Transactions on Robotics 41 (2025) 21642183.
    doi:10.1109/TRO.2025.3548523.



                                            75
[25] X. Lu, Y. Zhou, J. Mai, K. Dai, Y. Xu, S. Shen, Event-based visual-
    inertial state estimation for high-speed maneuvers, IEEE Transactions
    on Robotics 41 (2025) 44394458. doi:10.1109/TRO.2025.3584544.


[26] Z. Zhao, Q. Liu, D. Li, Z. Li, T. Xia, C. Yan, Q. Li, et al., ReSemGS-
    SLAM: Real-time semantic Gaussian splatting SLAM based on semantic
    consistency perception, Knowledge-Based Systems 344 (2026) 116055.
    doi:10.1016/j.knosys.2026.116055.


[27] X. Qin, H. Ye, C. He, X. Zhang, Deblur-aware Gaussian splatting simul-
    taneous localization and mapping, Knowledge-Based Systems 316 (2025)
    113366. doi:10.1016/j.knosys.2025.113366.


[28] J. O'Keefe, J. Dostrovsky, The hippocampus as a spatial map: prelimi-
    nary evidence from unit activity in the freely-moving rat, Brain Research
    34 (1) (1971) 171175. doi:10.1016/0006-8993(71)90358-1.


[29] E. Krop, J. E. Carmichael, M.-B. Moser, E. I. Moser, Speed cells
    in the medial entorhinal cortex, Nature 523 (7561) (2015) 419424.
    doi:10.1038/nature14622.


[30] E. I. Moser, M.-B. Moser, B. L. McNaughton, Spatial representation
    in the hippocampal formation: a history, Nature neuroscience 20 (11)
    (2017) 14481464. doi:10.1038/nn.4653.


[31] M. J. Milford, G. F. Wyeth, Mapping a suburb with a single camera us-
    ing a biologically inspired slam system, IEEE Transactions on Robotics
    24 (5) (2008) 10381053. doi:10.1109/TRO.2008.2004520.


[32] F. Coelho, J. V. T. Borges, P. Padrao, J. Fuentes, R. R. Costa, L. Hsu,
    L. Bobadilla, OpenRatSLAM2: A bioinspired SLAM approach for un-
    manned surface vehicles, arXiv:2509.19522, https://arxiv.org/abs/
    2509.19522 (2025). doi:10.48550/arXiv.2509.19522.
[33] M. Walczak, R. Aalishah, W. Mackey, B. Story, D. L. Boothe, N. Way-
    towich, X. Lin, T. Mohsenin, EDEN: Entorhinal driven egocentric nav-
    igation toward robotic deployment, arXiv:2506.03046, https://arxiv.
    org/abs/2506.03046 (2025). doi:10.48550/arXiv.2506.03046.




                                    76
[34] J. Steckel,    H. Peremans,   Batslam:   Simultaneous localization and
    mapping using biomimetic sonar,         PLoS One 8 (1) (2013) e54076.
    doi:10.1371/journal.pone.0054076.


[35] F. Yu, J. Shang, Y. Hu, M. Milford, Neuroslam: a brain-inspired slam
    system for 3d environments, Biological Cybernetics 113 (5-6) (2019) 515
    545. doi:10.1007/s00422-019-00806-9.


[36] D. Shen,   G. Liu,   T. Li,   F. Yu,   F. Gu,   K. Xiao,   X. Zhu,   ORB-
    NeuroSLAM: A brain-inspired 3-d SLAM system based on ORB fea-
    tures, IEEE Internet of Things Journal 11 (7) (2024) 1240812418.
    doi:10.1109/JIOT.2023.3335417.


[37] T. Lu, Z. Wang, X. Fan, Y. Shen, X. Shao, Hybrid-NeuroSLAM: A
    neurobiologically inspired hybrid visual-inertial SLAM method for large
    scale environment, IEEE Robotics and Automation Letters 10 (7) (2025)
    74847491. doi:10.1109/LRA.2025.3574995.


[38] C. A. P. Pizzino, R. R. Costa, D. Mitchell, P. A. Vargas, NeoSLAM:
    Long-term SLAM using computational models of the brain, Sensors
    24 (4) (2024) 1143. doi:10.3390/s24041143.


[39] Z. Tang, X. Wang, C. Yang, Z. Chen, Z. Zeng, A bionic localization
    memristive circuit based on spatial cognitive mechanisms of hippocam-
    pus and entorhinal cortex, IEEE Transactions on Biomedical Circuits
    and Systems 18 (3) (2024) 552563. doi:10.1109/TBCAS.2024.3350135.


[40] T. Nakashima,     S. Otake,   A. Taniguchi,     K. Maeyama,   L. El Ha,
    T. Taniguchi, H. Yamakawa, Hippocampal formation-inspired global self-
    localization:   Quick recovery from the kidnapped robot problem from
    an egocentric perspective, Frontiers in Computational Neuroscience 18
    (2024) 1398851. doi:10.3389/fncom.2024.1398851.


[41] J.-R. Ruiz-Sarmiento, C. Galindo, J. Gonzalez-Jimenez, Building mul-
    tiversal semantic maps for mobile robot operation, Knowledge-Based
    Systems 119 (2017) 257272. doi:10.1016/j.knosys.2016.12.016.


[42] Z. Wang, G. Tian, X. Shao, Home service robot task planning using
    semantic knowledge and probabilistic inference, Knowledge-Based Sys-
    tems 204 (2020) 106174. doi:10.1016/j.knosys.2020.106174.



                                      77
[43] S. Wang, D. Liu, Knowledge representation and reasoning for qual-
     itative spatial change, Knowledge-Based Systems 30 (2012) 161171.
     doi:10.1016/j.knosys.2012.01.009.


[44] N. Kim, J. Park, M. Hong, S. Oh, Semantic environment atlas for
     object-goal navigation, Knowledge-Based Systems 304 (2024) 112446.
     doi:10.1016/j.knosys.2024.112446.


[45] M. A. Goodale,           A. D. Milner,         Separate visual pathways for per-
     ception and action,           Trends in Neurosciences 15 (1) (1992) 2025.
     doi:10.1016/0166-2236(92)90344-8.


[46] M. Mishkin, L. G. Ungerleider, K. A. Macko, Object vision and spatial
    vision: two cortical pathways, Trends in Neurosciences 6 (1983) 414417.
     doi:10.1016/0166-2236(83)90190-X.


[47] J.   J.   DiCarlo,    D.      Zoccolan,    N.   C.   Rust,    How    does     the   brain
     solve     visual   object     recognition?,     Neuron   73   (3)    (2012)    415434.
     doi:10.1016/j.neuron.2012.01.010.


[48] C.   J.   Duy,     R.   H.    Wurtz,     Sensitivity   of   mst    neurons    to   optic
     ow stimuli. ii. mechanisms of response selectivity revealed by small-
     eld stimuli,      Journal of Neurophysiology 65 (6) (1991) 13461359.
     doi:10.1152/jn.1991.65.6.1346.


[49] A. Vaswani, N. Shazeer, N. Parmar, J. Uszkoreit, L. Jones, A. N. Gomez,
     L. Kaiser, I. Polosukhin, Attention is all you need, in:                 Advances in
     Neural Information Processing Systems, Vol. 30, 2017, pp. 59986008.


[50] W. Lin, T. Liu, K. Ren, Q. Chen, Cross-domain UAV pose estimation:
    A novel attempt in UAV visual localization, Knowledge-Based Systems
    317 (2025) 113449. doi:10.1016/j.knosys.2025.113449.


[51] X. Li, et al., RIM: A retrieval-in-matching framework for cross-domain
     global visual localization of UAVs, Knowledge-Based Systems (2026).
     doi:10.1016/j.knosys.2026.117027.


[52] A. Ghasemieh, R. Kashef, Towards explainable articial intelligence in
     deep vision-based odometry, Computers and Electrical Engineering 115
    (2024) 109127. doi:10.1016/j.compeleceng.2024.109127.




                                               78
[53] É. Zablocki, H. Ben-Younes, P. Pérez, M. Cord, Explainability of deep
    vision-based autonomous driving systems: Review and challenges, In-
    ternational Journal of Computer Vision 130 (10) (2022) 24252452.
    doi:10.1007/s11263-022-01657-x.


[54] T.   Sakai,   T.   Nagai,    Explainable   autonomous   robots:   A   sur-
    vey and perspective,         Advanced Robotics 36 (56) (2022) 219238.
    doi:10.1080/01691864.2022.2029720.


[55] A. Rosinol, M. Abate, Y. Chang, L. Carlone, Kimera: An open-source
    library for real-time metric-semantic localization and mapping, in: 2020
    IEEE International Conference on Robotics and Automation (ICRA),
    2020, pp. 16891696. doi:10.1109/ICRA40945.2020.9196885.


[56] A. Rosinol, A. Violette, M. Abate, N. Hughes, Y. Chang, J. Shi,
    A. Gupta, L. Carlone, Kimera: From SLAM to spatial perception with
    3D dynamic scene graphs, The International Journal of Robotics Re-
    search 40 (1214) (2021) 15101546. doi:10.1177/02783649211056674.


[57] A. Dosovitskiy, G. Ros, F. Codevilla, A. Lopez, V. Koltun, Carla:
    An open urban driving simulator, in: Conference on Robot Learning,
    PMLR, 2017, pp. 116.


[58] A. Geiger, P. Lenz, R. Urtasun, Are we ready for autonomous driving?
    the kitti vision benchmark suite, in: 2012 IEEE Conference on Computer
    Vision and Pattern Recognition (CVPR), IEEE, 2012, pp. 33543361.
    doi:10.1109/CVPR.2012.6248074.


[59] J. Sturm, N. Engelhard, F. Endres, W. Burgard, D. Cremers, A bench-
    mark for the evaluation of rgb-d slam systems, in: 2012 IEEE/RSJ Inter-
    national Conference on Intelligent Robots and Systems (IROS), IEEE,
    2012, pp. 573580. doi:10.1109/IROS.2012.6385773.


[60] M. J. Milford, G. F. Wyeth, SeqSLAM: Visual route-based navigation
    for sunny summer days and stormy winter nights, in: 2012 IEEE In-
    ternational Conference on Robotics and Automation, IEEE, 2012, pp.
    16431649. doi:10.1109/ICRA.2012.6224623.


[61] Z. Teed, J. Deng, Droid-slam: Deep visual slam for monocular, stereo,
    and rgb-d cameras, in: Advances in Neural Information Processing Sys-
    tems (NeurIPS), Vol. 34, 2021, pp. 1655816569.


                                        79
[62] W. Wang, Y. Hu, S. Scherer, Tartanvo: A generalizable learning-based
    vo, in: Conference on Robot Learning (CoRL), 2021, pp. 17611772.


[63] S. Wang, R. Clark, H. Wen, N. Trigoni, Deepvo:           Towards end-to-
    end visual odometry with deep recurrent convolutional neural networks,
    in: 2017 IEEE International Conference on Robotics and Automation
    (ICRA), IEEE, 2017, pp. 20432050. doi:10.1109/ICRA.2017.7989236.


[64] I. Cvi²i¢, I. Markovi¢, I. Petrovi¢, Soft2: Stereo visual odometry for road
    vehicles based on a point-to-epipolar-line metric, IEEE Transactions on
    Robotics 39 (1) (2023) 273288. doi:10.1109/TRO.2022.3188121.


[65] I. Cvi²i¢, J. esi¢, I. Markovi¢, I. Petrovi¢, Soft-slam:   Computation-
    ally ecient stereo visual slam for autonomous uavs, Journal of Field
    Robotics 35 (4) (2018) 578595. doi:10.1002/rob.21762.


[66] T. Qin, J. Pan, S. Cao, S. Shen, Vins-fusion:        A robust and versa-
    tile visual-inertial-state estimator with automatic conguration, arXiv
    preprint arXiv:1808.00903 (2018).


[67] R. Mur-Artal, J. D. Tardós, ORB-SLAM2: An open-source SLAM sys-
    tem for monocular, stereo, and RGB-D cameras, IEEE transactions on
    robotics 33 (5) (2017) 12551262. doi:10.1109/TRO.2017.2705103.


[68] C. Godard, O. Mac Aodha, M. Firman, G. J. Brostow, Digging into
    self-supervised monocular depth estimation, in:        Proceedings of the
    IEEE/CVF International Conference on Computer Vision (ICCV), 2019,
    pp. 38283838. doi:10.1109/ICCV.2019.00393.




                                      80


