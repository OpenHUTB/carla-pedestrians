所有命令都需显式外部数据路径与新输出路径。无需CARLA即可运行合成测试：python -B -m unittest discover -s tests -v。数据准备使用images.csv、JSON格式的calibration.yaml、noisy gyro CSV和200帧VO CSV；评价使用单独的真值路径及预期SHA256。
