# KBS 投稿前单轮审稿

日期：2026-12-10  
稿件：`NeuroSLAM_KBS.pdf`（79 页）与 `supplementary_KBS.pdf`（8 页）

## Review setup

- **Input scope**：英文正文全文、补充材料 S.7、表 S1/S2、摘要与局限段。重点检查本轮 ORB-SLAM3 单目惯性排除、双目对照和 KBS 期刊适配。
- **Assessment boundary**：单一审稿人视角，不是三份互盲审稿。未检查代码仓库、原始日志和完整实验资产，只依据稿件中的表格、正文和补充材料。此报告不是编辑决定。
- **Shared manuscript claim summary**：NeuroLocMap 的核心主张是结构可解释性，不是全面性能领先。系统用十状态 EKF、显式经验图和网格细胞/头朝向细胞读出，使状态、闭环决策和消融贡献可检查；精度只要求保持可比。
- **Visible evidence base**：正文 p1–79，补充材料 p1–8；关键位置为正文 p55–56 的 Public Systems 段、p72 的 Limitations and Future Work，补充材料 p6–7 的 S.7 和 p7–8 的 Table S1/S2。
- **Missing materials affecting confidence**：ORB 单目惯性的完整调试日志、双目重渲染序列、VINS/OpenVINS 原始轨迹未随稿提供。稿件对失败模式的说明因此只能按文中报告评估。

## Reviewer 1

### Overall assessment

The revision handles the ORB-SLAM3 problem in the right direction. The manuscript no longer counts the failed monocular-inertial run as a zero, and it supplies two positive controls, pure monocular on the same images and the same binary on EuRoC, plus a stereo run with metric scale. This is a defensible and honest treatment. The central interpretability case does not depend on the missing monocular-inertial baseline, so I would not block the paper on that issue alone.

The remaining weaknesses are mostly framing and scope, not new experiments. The manuscript sometimes still lets the stereo comparison read as a ranking even while disclaiming ranking. S.7 now states the exclusion clearly but no longer records what was varied in the configuration search, so a referee may still suspect an implementation or configuration error. The KBS-specific decision-support case is argued conceptually but not demonstrated at the level of a decision task. These are revision items, not reasons to rerun ORB.

### Who would be interested in the results, and why

Researchers working on brain-inspired SLAM, interpretable robot state estimation, and knowledge-based spatial representations would be interested. The explicit experience graph and the fixed-field loop records are the parts that distinguish the system from a standard optimizer, and they are the parts a KBS reader can inspect. A reader from autonomous driving would care about the scale branch and the failure analysis, but would likely want a clearer statement of what decision changes because the map is auditable.

### Major strengths

- The ORB exclusion is transparent and does not hide a failed run as a zero.
- The positive controls are well chosen. Pure monocular on the same 145–205 s window and the same binary on EuRoC separate implementation failure from configuration failure.
- The stereo result is reported with its sensor asymmetry stated, and the paper explicitly says it is not a controlled ranking.
- The limitations section already acknowledges single-run town comparisons, the simulation-heavy evidence base, and the lack of a four-town external comparison.
- The KBS framing is present in the introduction. The experience graph, cell populations, gate constants and decision records are presented as inspectable knowledge forms, not as a learned black box.

### Major Concerns

#### R1-M1 [claim-moderation]

**Severity** Major  
**Blocking** No  
**Claim pointer** The stereo ORB-SLAM3 run reaches 19.33 m ATE against 17.31 m for NeuroLocMap and 17.47 m for EKF+scale, and is described as an external magnitude reference rather than a controlled ranking.  
**Evidence pointer** Main text p55–56, Table S1 and Table S2 in Supplementary p7–8, S.7 p6–7.  
**Concern** The paragraph gives the stereo number first and then says it is not a ranking. The word “against” and the immediate listing of the two lower internal numbers still invite the reader to read a ranking. This matters because the stereo run uses two rendered views and no IMU, while NeuroLocMap uses one view and the IMU. The comparison is therefore not same-input, and the manuscript cannot claim superiority from it. The current disclaimer is correct but arrives after the rhetorical comparison.  
**Why it matters** A KBS referee may treat this as having it both ways. It weakens the credibility of the otherwise careful exclusion and makes the external baseline look selected to produce a favorable number.  
**Resolution test** Rewrite the sentence so the stereo run is introduced as a context point, not as an opponent, for example “the stereo run lands in the same error range, at 19.33 m, alongside 17.31 m for NeuroLocMap and 17.47 m for EKF+scale.” Add one explicit sentence that the comparison does not establish that NeuroLocMap outperforms ORB-SLAM3. No new experiment is required.

#### R1-M2 [mechanism-evidence]

**Severity** Major  
**Blocking** No  
**Claim pointer** The monocular-inertial configuration did not produce a complete trajectory because the map reset before a metric seed survived.  
**Evidence pointer** Main text p55, S.7 p6–7, Table S2 p8.  
**Concern** The manuscript establishes that the ORB implementation works on pure monocular and EuRoC, but it does not say what was varied in the monocular-inertial configuration search. The current S.7 mentions same-clock capture, ideal IMU, 640×480 and 10 Hz controls, but the earlier details on IMU time offset, lever arm, initialization thresholds, feature count and frame rate have been removed. A referee can accept the exclusion as transparent, but may still ask whether the configuration was explored or simply abandoned.  
**Why it matters** This is exactly the advisor’s original objection. The positive controls answer “is ORB broken?” They do not fully answer “is the configuration the reason?” The paper needs to distinguish a bounded negative result from an unexplained failure.  
**Resolution test** Add two or three sentences to S.7 listing the axes that were varied, without dumping the full log, and state plainly that none produced a full trajectory. If the authors do not want to claim a root cause, say so explicitly. Either way, the reader should see that the exclusion follows a bounded search rather than a single failed run.

#### R1-M3 [journal-fit]

**Severity** Major  
**Blocking** No  
**Claim pointer** The pose supports decisions a driver or planner actually makes, whether a place has been visited, whether the estimate may be anchored to it, and how far the unobserved drift can have grown.  
**Evidence pointer** Abstract p1–2, Introduction p4, Limitations p72.  
**Concern** The KBS scope asks for systems that support human decision-making, learning and action. The manuscript argues that the state and loop records are inspectable, and it explicitly says it does not measure whether explanations are easier for a human to use. That is honest, but it leaves the decision-support claim at the level of a conceptual example. There is no decision task, worked case, or user-facing evaluation showing what a planner or driver would do differently because of the graph.  
**Why it matters** A KBS editor may read the paper as a SLAM systems paper with an interpretability argument, rather than a knowledge-based system that supports a decision. The technical contribution can survive that reading, but the journal fit is weaker than the manuscript currently implies.  
**Resolution test** Add one concrete worked decision case using the recorded fields, for example a loop candidate that is accepted or rejected and how the record lets a planner decide whether to re-anchor. Alternatively, narrow the decision-support language to “auditable state and decision records” and remove the stronger claim that the system already supports driver or planner decisions. A full user study is not required for this revision.

### Minor Comments

#### R1-m1 [figures-and-tables]

**Severity** Minor  
**Affected element** Table S1 note.  
**Evidence pointer** Supplementary p7–8.  
**Issue** The note says NeuroLocMap reads 15.31 m under Sim(3) while the table reports 17.31 m under SE(3). Both can be correct, but the two numbers appear close together without a local explanation. A reader may read this as an inconsistency.  
**Required correction** State in the same note that 15.31 m is the Sim(3) value and 17.31 m is the SE(3) value used in the table, or move the 15.31 m sentence to a separate sentence with the caliber named first.

#### R1-m2 [writing-clarity]

**Severity** Minor  
**Affected element** The phrase “record-time repair” in the main text.  
**Evidence pointer** Main text p55.  
**Issue** The term is used as if the reader already knows the EuRoC timestamp defect. The supplement explains it, but the main text does not.  
**Required correction** Define it once in the main text as correcting the ROS record times from the header stamps, or replace it with “after correcting the EuRoC timestamps.”

#### R1-m3 [claim-moderation]

**Severity** Minor  
**Affected element** “The same implementation yields 227 poses” in the main text.  
**Evidence pointer** Main text p55.  
**Issue** “Same implementation” can mean the same codebase, the same binary, or the same configuration. The intended meaning is the same ORB-SLAM3 binary, not the same CARLA configuration.  
**Required correction** Say “the same ORB-SLAM3 binary” once.

#### R1-m4 [statistical-rigor]

**Severity** Minor  
**Affected element** Town-level performance claims.  
**Evidence pointer** Main text p55–56, Limitations p72, Table 9/10.  
**Issue** The town comparisons are single runs, and repeats cover only two towns. The manuscript acknowledges this, but some sentences still read as established comparative findings rather than descriptive single-run results.  
**Required correction** Label the town rows explicitly as single-run descriptive results in the paragraph where the comparisons are summarized, or add the repeat count to the sentence that makes the strongest claim.

### Technical failings that need to be addressed before the case is established

No blocking technical failing. R1-M1 and R1-M2 should be fixed before submission because they affect how the external baseline and the exclusion are read. R1-M3 is a journal-fit issue that can be handled with one worked example or a narrower claim.

### Assessment against KBS criteria

- **Knowledge-based system**：Moderate to strong. The experience graph, cell populations and gate records are explicit knowledge forms, but the decision-support use is argued rather than shown.
- **Theory and practice in balance**：Strong on engineering and system integration, moderate on formal knowledge representation. The paper is not only a system report, but the knowledge layer could be tied more directly to a decision task.
- **Support for human decision**：Weakest axis. The manuscript explicitly avoids a usability claim, which is honest, but KBS readers will want at least one concrete decision example.
- **Relation to mainstream AI**：Adequate. ORB-SLAM3 and VINS are discussed, but the only same-input external baseline is missing. The paper should not overstate the external comparison.
- **Application domain adequacy**：Adequate for autonomous driving. The CARLA plus KITTI evidence is reasonable, though simulation-heavy. The limitations already say this.

### Recommendation posture

Supportive after minor revision. The central interpretability case is not blocked by the ORB exclusion. The paper should not be sent with the current “against” phrasing and without a short record of the configuration search. No new ORB runs are needed for this revision.

## Author-facing synthesis

### What is already strong

The ORB problem is now handled in the right way. The paper does not hide the failed run, does not score it as zero, and gives the reader two positive controls. The supplement is much more readable than the earlier experimental-log version. The central claim is also correctly scoped as structural interpretability rather than a performance win.

### What to fix before sending to the advisor

1. Replace the “19.33 against 17.31” sentence with a context sentence. Make clear that the stereo run is not a same-input opponent.
2. Add a short paragraph in S.7 listing what was varied in the monocular-inertial configuration search. Do not add the full log. Say plainly that no full trajectory was obtained.
3. Add one worked decision example, or narrow the decision-support claim. This is the main KBS-specific revision.
4. Fix the Table S1 note so 15.31 m and 17.31 m are clearly labeled by caliber.
5. Replace “same implementation” with “same ORB-SLAM3 binary” in the main text.

### What not to do

Do not run more ORB parameter sweeps for this review. Do not add a claim that NeuroLocMap outperforms stereo ORB-SLAM3. Do not describe the monocular-inertial failure as a property of CARLA or as geometric unobservability. The current exclusion language is stronger precisely because it stays bounded.

## Risk / unsupported claims

- “NeuroLocMap outperforms stereo ORB-SLAM3” is not supported by the current comparison and should not appear in the abstract, introduction or conclusion.
- “The system supports driver or planner decisions” is a conceptual claim, not an empirically demonstrated decision benefit.
- The root cause of the monocular-inertial reset is not established. The paper should present it as a bounded negative result, not as a diagnosed mechanism.
- Town-level comparisons are single-run descriptions. They cannot support significance claims without the repeats that the limitations already say are missing.
