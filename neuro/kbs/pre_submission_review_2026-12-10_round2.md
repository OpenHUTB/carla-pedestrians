# KBS 稿件第二轮审稿

**稿件**：Brain-Inspired 4-DoF Localization-Mapping with Hippocampal--Entorhinal Spatial Representations  
**审稿对象**：`NeuroSLAM_KBS.pdf`，80 页；`supplementary_KBS.pdf`，8 页；并核对 `experiment_section.tex` 与 `supplementary.tex` 的相关段落。  
**日期**：2026-12-10  
**审稿边界**：单审稿人一遍，不是三份互盲报告。本轮不重跑实验，只判断当前稿件的论证、证据链和内部一致性。旧报告 `pre_submission_review_2026-12-10.md` 针对 79 页旧稿，不作为本轮结论。

## 结论

A 方案确实比上一版前进了一步：它把“decision support”从一个概念写成了一个具体的、带标量的接口片段，而且把 claim 收在“auditable verdicts a decision layer can consume”，没有再声称 driver/planner benefit。这个方向是对的。

但按当前稿，我还不能建议直接投稿。**A 目前补上的是 interface-level / record-level evidence，不是 decision-level evidence**。它证明“这条记录可以被读、被核对”，没有证明“一个 decision layer 或人使用这条记录做出了更好的决定”。论文自己已经把边界写清楚了，这不算致命；真正需要先处理的是下面两个 Major：审计记录本身对不上，以及“每个精度变化都可归因于一个 operator”与自身消融结果冲突。

**Recommendation posture**：Major revision，支持在两项 Major 和下述 Minor 修完后重新评估；不需要新增实验，但需要把记录、计数和 claim 的粒度改到自洽。

## Review setup

- **Input scope**：完整英文主稿 80 页，补充材料 8 页，重点核对 Abstract、Section 1、Section 4.3、Section 4.4、A worked decision episode、Table 13、Table 14、Table 16、Figure 8、Figure 9、Limitations、Conclusion。
- **Assessment boundary**：单审稿人，非三份互盲；没有作者回复的现场答辩，也没有重新执行代码。页码以当前 80 页 PDF 为准。
- **Shared manuscript claim summary**：论文的主 claim 是 structural interpretability，不是 benchmark margin；每一个状态、每一次 loop decision 和每一个消融变化都应该可读、可核、可复现。A 段进一步主张 KITTI 09 的接受事件可以作为一个 worked decision episode。
- **Visible evidence base**：主稿表格、图、A 段、补充材料 S.1、S.5、S.7，以及当前 tex 源文件。
- **Missing materials affecting confidence**：没有用户研究，没有 policy evaluation，也没有真实驾驶决策任务；论文明确不声称这些，因此本轮不把“缺少 user study”本身当作 Major。

## Reviewer 1

### Overall assessment

这是一篇证据纪律明显高于平均水平的系统论文。作者知道自己的优势在结构可解释性，不在全面性能领先；大量段落主动写出 single-run、in-sample、失败模式和不可比口径，这一点应该保留。A 段的加入也使 KBS 的“知识系统支持决策”这条轴比上一版更具体。

当前问题不是“做得不够多”，而是“写出来的记录和 claim 还没有完全对上”。新加的 A 段把审稿人的注意力集中到了审计记录上，而 Table 14、Figure 9 和正文的计数恰好在这里出现了不一致。另一条是全文最强的那句“every accuracy change ... attributable to one operator”，与 Section 4.3 自己承认的 coupled ablation 相冲突。两者都是可以通过改写和补表解决的，不需要新实验。

### Who would be interested in the results, and why

KBS 中做知识表示、可审计空间记忆、机器人定位与认知地图的读者会关心。文章的吸引力不在于“又一个 VIO”，而在于把 experience graph、grid/head-direction readout、gate verdict 写成可以逐项检查的结构。做 SLAM 系统评估的读者也会关心它对 single-run、held-out 和失败案例的处理方式。

### Major strengths

1. **A 段的方向正确**。它没有把 loop closure 当成一个黑箱边，而是把“认出地点、回忆路径、gate 核对、接受后重锚定”拆成四步，并给出 similarity、inlier share、residual、offset 和 shape error 的具体数值。这比单纯说“我们的 gate 可解释”有说服力。
2. **claim 已经主动收窄**。Introduction 的“auditable verdicts a decision layer can consume”、A 段的“not a user study”“no driver or planner benefit”“layer above the interface remains unimplemented”，都把边界写在了明处。这比上一版安全。
3. **失败与不可比口径写得诚实**。KITTI 07 的 in-sample embedding、KITTI 09 的 held-out、Town07 的 loop adds error、scale head 的 sim-to-real failure，都没有被藏起来。
4. **补充材料的 negative result 处理得当**。ORB-SLAM3 单目惯性没有完整轨迹时明确排除而不是记 0，VINS/OpenVINS 作为 failure-mode record 而非 ranking，这些写法符合 KBS 对技术诚实性的要求。

### Major Concerns

#### R1-M1 [evidence-audit]

**Severity** Major  
**Blocking** No  
**Axis** evidence consistency / auditability  
**Claim pointer**：gate 对每个 candidate 写一条包含 verdict 的记录，Table 14 把这个 population 穷举列出，读者可以据此核对接受与拒绝。  
**Evidence pointer**：Section 4.4，p58；Table 14，p59；Table 16，p67；Figure 9，p67；A 段，p60--61。

**Concern**：

这一条不是单个笔误，而是同一套审计记录在四个地方的计数和字段对不上。

1. p58 写“four distinct candidates on 07 over the whole 0.90--0.96 sweep”。Table 14 实际列了 **6 条** KITTI 07 记录：1065→7、1043→7、1094→149、1048→2、1101→148、954→189。不是 4 条。
2. Table 14 的 caption 说“The verdict applies the five-threshold rule with the 0.30 inlier floor”，但表头只有 Seq、Edge、First τ、sim、Inliers、Res.、Local，**没有 verdict 列**。正文 p58 又说每条记录有“a verdict”，Table 14 却看不到接受/拒绝，读者无法核对。
3. p66 明确写 τ=0.90 时 gate-on 保留的是 1043→7，shape error 从 20.82 降到 15.60；Table 16 也给出 .90 的 gate-on accepted = 1。Figure 9 的 caption 却说“four loop edges the gate accepts across the sweep”，图中只标了 1065→7、1048→2、1101→148、954→189，**漏掉了 1043→7**。于是“4 条”既可能是 candidate 数，也可能是 accepted 数，但两种解释都与某张表冲突。
4. 术语也不完全一致。p58 的规则列了 similarity、persistence、heading、frame separation、correction budget、inlier 共 6 个条件，caption 和 A 段却称“five-threshold rule”。A 段 p61 列的五个量里还包含 geometric residual，但 residual 在正文里是诊断标量，不是 gate 的接受条件。读者无法从文字唯一重建 verdict。

**Why it matters**：

A 段是这一版对 KBS fit 的主要补强，它的价值全在“记录可以被审计”。如果 candidate 数、accepted 集和 verdict 字段在三张图表里对不上，审稿人就会认为这条新证据仍是叙述性的，而不是可复现的记录。这不是实验设计问题，但会直接削弱 M3 的完成度。

**Resolution test**：

- 明确区分 candidate 与 accepted：p58 改成“6 个 candidate，其中 4 个在不同阈值下被接受”或按真实数字改写；不要再用一个“four”同时指两种对象。
- Table 14 增加 verdict 列，至少写 accept/reject 及拒绝原因（similarity、persistence、heading、separation、budget、inlier 中的哪一项）。如果不便加列，就把 caption 改为“本表只列 candidate 字段，verdict 见正文规则”，不要承诺表中不存在的字段。
- Figure 9 要么补上 1043→7，要么把 caption 改成“four representative candidates”，并说明 1043→7 在 .90 阈值下被接受但未画出。更好的做法是补上，因为正文和 Table 16 都依赖它。
- 把“five-threshold rule”与六个条件的表述统一。建议写成“five gate thresholds plus the correction-budget check”，并在 A 段明确 residual 是排序/诊断量，不是 gate 的硬条件。
- 在 A 段用 Table 14 中已有的低 inlier 记录（例如 1101→148、954→189）指出一个**实际观察到的 reject**，而不是只写“had the record carried a reject”的反事实。这样既不需要新实验，也能让 reject 分支有证据。

#### R1-M2 [claim-evidence]

**Severity** Major  
**Blocking** Yes  
**Axis** claim calibration / ablation attribution  
**Claim pointer**：Abstract 和 Introduction 说“every accuracy change in the ablations reported here is attributable to one operator”。  
**Evidence pointer**：Abstract，p1；Section 4.3，p54；Table 13；Conclusion，p70。

**Concern**：

Section 4.3 自己写得很清楚：grid-cell 和 head-direction 两个消融行“nearly identical by construction”，因为两者构成 coupled position/heading encoder；“disabling either collapses the same node-transition signal”，所以“does not separate the origin of the degradation”。Table 13 的数字也支持这一点：Town05 两行都是 41.14 m，Town10HD 都是 18.60 m，KITTI 07 都是 13.94 m，Town07 是 39.65/39.49，Town03 是 22.77/22.54。也就是说，数据不能把变化分别归给 grid cells 和 head-direction cells；论文只能把两者作为一个耦合模块来谈。

但 Abstract 用的词是“one operator”，Conclusion 用的是“one module”。前者比后者强，而且与 Section 4.3 的“does not separate the origin”直接冲突。审稿人会把这看成 headline claim 与自身证据不一致，而不是措辞小问题。

**Why it matters**：

Structural interpretability 是全文的主 claim。如果最核心的“每个精度变化可归因于一个 operator”在耦合消融上不成立，读者会怀疑“结构可解释”是不是只适用于部分模块。这个冲突不需要新实验，但必须把 claim 的粒度改到与证据一致。

**Resolution test**：

- 把 Abstract/Introduction 的“one operator”改成“one module”，或明确写“one operator or one coupled operator pair”。
- 在 Section 4.3 和 Table 13 的 caption 中把 grid/HDC 标成 coupled pair，说明这两行是联合消融，不能分别归因；KITTI 07 行明确写“carries no information about the cell contribution”，不要让它看起来像支持 cell 有效性的证据。
- 如果作者坚持“one operator”的强说法，就需要一个能把 grid 和 head-direction 分离的实验或分析；当前稿没有，且这不是本轮必须补的实验。更经济的选择是降级 claim。
- 统一 Abstract、Introduction、Section 4.3、Conclusion 的粒度。Conclusion 现在写“one module”，可以作为修改的基准。

### Minor Comments

#### R1-m1 [production]

**Severity** Minor  
**Affected element**：Abstract 长度。  
**Evidence pointer**：p1。  
**Issue**：按当前 PDF 抽取，Abstract 约 254 个英文词；本地 KBS profile 给的上限是 250 词。数字不一定正好等于期刊模板的计数，但已经贴边，最好主动压到 245 左右。  
**Required correction**：删 5--10 个词，优先删重复的“rather than”“not pursued”一类修饰，不要删数字、数据集和 held-out 限定。

#### R1-m2 [figure consistency]

**Severity** Minor  
**Affected element**：Figure 8 的 RMSE 数值。  
**Evidence pointer**：p65，panel (b) 写“RMSE: NLM 13.81 / EKF 17.35 / VO 27.84 m”，caption 写“RMSE 13.94 m”，Table 11 也是 13.94 m。  
**Issue**：同一张图内 panel 与 caption 相差 0.13 m。读者会先看图，再对表，容易认为主结果没有对齐。  
**Required correction**：把 panel 改成 13.94，或在 caption 中说明 13.81 是另一种对齐口径；当前没有这种说明，最安全的做法是改成 13.94。

#### R1-m3 [terminology consistency]

**Severity** Minor  
**Affected element**：Supplementary 的“record-time repair”。  
**Evidence pointer**：Supplementary p7；main text p55 已改成“header-stamp repair of its record times”。  
**Issue**：主文换了说法，补充材料仍保留旧术语“record-time repair”，而且没有解释 repair 具体做了什么。上一轮的 m2 在主文里算解决了，补充材料还留了一条尾巴。  
**Required correction**：补充材料统一改成“header-stamp repair of its record times”，并补一句“用 bag 的 header stamp 替换/修正 record time”的具体含义；如果只是时间戳替换，就直接说清楚，不要再保留“repair”这个未定义词。

#### R1-m4 [claim precision]

**Severity** Minor  
**Affected element**：A 段结尾“the knowledge the map stores is enough to support an auditable decision”。  
**Evidence pointer**：p61。  
**Issue**：这句话把 gate 的阈值、ORB 校验和 residual 都算进了“map stores”。实际上 map 存的是节点、边和局部度量；gate 的判定还依赖 similarity、inlier、heading、persistence 等外部检查。说“map stores is enough”会把 map 的角色说过头。  
**Required correction**：改成“the map's knowledge, together with the gate's recorded checks, is enough to support an auditable decision”或“the record the map and gate expose is enough”。这是措辞修正，不改变 A 段的结论。

### Technical failings that need to be addressed before the case is established

- **R1-M2** 是 blocking：当前 headline 的“one operator”归因与 Section 4.3 的 coupled ablation 冲突，必须降级或补分离证据。
- **R1-M1** 是非 blocking 的 Major，但它是 A 段的核心证据链；在修完之前，A 只能算“有记录”，还不能算“可审计的记录”。

### Assessment against KBS criteria

- **Originality**：中上。把 hippocampal-entorhinal 结构落成可读的 experience graph 和 gate record，比单纯追求 ATE 的 VIO 更有辨识度；但“brain-inspired”部分主要是结构映射，不是新的神经机制。
- **Scientific importance**：对 KBS 的 knowledge representation / decision support 读者有意义，尤其是一个可检查的空间记忆接口。不是广谱高影响，但 scope 是合适的。
- **Interdisciplinary readership**：机器人、认知建模、知识系统三边都能读；A 段是全文最适合跨领域读者的一节。
- **Technical soundness**：整体强，尤其对 single-run、in-sample、held-out、失败模式的标注。当前扣分主要在审计记录的计数/字段不一致，以及 claim 粒度与消融证据不一致。
- **Readability**：80 页偏长，但结构清楚；A 段可读性最好。Table 14 和 Figure 9 修好后，读者会更容易相信“记录”这条线。
- **KBS fit**：A 段把 fit 从“概念”推进到“接口”，但仍是 single worked episode，不是 user study 或 policy evaluation。按论文自己写的边界，这是可以接受的；不要在 cover letter 或 response 里把它说成“decision-level validation”。

### Recommendation posture

**Major revision, supportive after technical corrections.** 不需要新增实验；需要把 R1-M1 的记录和计数修到自洽，把 R1-M2 的 claim 降到证据支持的粒度，再处理三个 Minor。修完后，这篇稿子的 KBS case 是站得住的，但不应把 A 段包装成“已经验证了决策层”。

## Single-review synthesis

这不是三份互盲报告的交叉综合，而是单审稿人的收束。

- **Strengths**：A 段方向正确，边界写得诚实；主稿对失败模式和不可比口径的处理明显优于常见投稿。
- **Blocking**：R1-M2，headline 的 operator-level attribution 与自身 coupled ablation 冲突。
- **Other major**：R1-M1，审计记录的 candidate 数、accepted 集和 verdict 字段在正文、Table 14、Table 16、Figure 9 之间对不上。
- **Most important issues before a strong case**：先把“记录”修成真正可重建的，再决定 A 段要不要声称“decision-level”；当前最合适的定位是“interface-level worked example”。

## Risk / unsupported claims

1. **“Every accuracy change ... attributable to one operator” 当前不被 Section 4.3 支持。** 这不是编辑层面的措辞问题，是 headline claim 与证据的冲突；必须降级为 module 或 coupled pair。
2. **A 段不是 decision-level evidence。** 它没有 policy evaluation，也没有 user study；论文自己说了，但 cover letter 的“decision use”措辞容易被读强，建议同步收窄为“interface demonstration”。
3. **Table 14 的 verdict 缺失使“record can be replayed”目前不可验证。** 这是 A 段最直接的风险点，也是 R1-M1 的核心。
4. **Figure 8 的 13.81 与 13.94 是局部但显眼的数字不一致。** 不影响结论，但会降低审稿人对表格纪律的信任。
5. **补充材料的“record-time repair”仍是旧术语。** 不影响主结果，但说明主文与 supplement 的 consistency sweep 还没有走完。
