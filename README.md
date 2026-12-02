# Pedestrian stereo / gyro quality-weighted rotation experiments

This portable staging bundle preserves the actual quality mechanism. B uses q_v from four temporal/PnP support measurements and q_g from blind gyro high-frequency residual quality. Target gyro weight=clip(q_g/(q_g+q_v),0.10,0.90); EMA beta=0.25. IMU roughness entry/recovery thresholds=2.5/2.0, each requiring2 completed quality windows. Rotation disagreement appears only inside SO(3) interpolation, never as the weight signal. Frozen policies and frontend parameters are in configs.

本轮主要观察到旋转误差改善。三方法采用相同冻结视觉XYZ，ATE没有额外改善；SE3平移RPE变化可能来自姿态耦合。seed是同一路线噪声/RNG重复，不等同独立人体样本或独立路线。完整B相对固定权重的平均旋转RPE下降31.18%；EMA减少权重反转但未证明精度收益；当前9组门控均未激活，无法证明门控或迟滞收益。既有IMU退化负结果和快速振荡反例仍有效。本包不是完整位置VIO、人体补偿、原生NLM回环或真实IMU验证。

## Test

Python3.12，依赖版本见requirements.txt。准备和检查不安装新依赖。

```bash
python -B -m unittest discover -s tests -v
python -B scripts/check_release.py --require-manifest
```

## Explicit offline entries

```bash
python -B scripts/run_stereo.py --help
python -B scripts/prepare_inputs.py --help
python -B scripts/run_vab.py --help
python -B scripts/run_ablation.py --help
python -B scripts/evaluate.py --help
python -B scripts/plot_results.py --help
```

路径均由CLI参数提供。prepare不读真值，V/A/B和实际质量消融只消费冻结数组；evaluate先核验输出manifest/时键，再读取用户提供且SHA匹配的独立真值。任何输出已存在即拒绝覆盖，纯V缺失时不以gyro冒充视觉跟踪成功。相机/body转换和gyro中点积分保留原数学定义，没有重调参数。合成测试不需要原始数据。

原始PNG、完整IMU/真值、状态数组、完整实验结果、失败日志、历史版本均不随仓库提交。results仅含正式紧凑摘要，figures仅含论文图；结果哈希和源函数提取说明见CLEAN_RELEASE_MANIFEST.json。原始绝对路径映射留在私有发布审计目录，不包含于本提交目录。

## Publication status

LICENSE目前仅记录授权链待核验，不是有效开源授权。目标公开仓库 https://github.com/OpenHUTB/carla-pedestrians 标注MIT，但未获得可核验的完整原许可证和本批源码归属确认。本目录技术可审查，发布仍受许可证来源核验阻塞。未提交或推送Git。
