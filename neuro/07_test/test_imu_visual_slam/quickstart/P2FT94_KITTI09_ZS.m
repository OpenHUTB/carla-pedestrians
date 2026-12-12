% P2FT94_KITTI09_ZS.m — 同一 tau=0.94, 但嵌入换成纯零样本 384-d (不经过 07 拟合的 W)
% 目的: 证明 09 的结论不依赖"投影到 07 嵌入空间"这一步, 是双重外推
% 其余参数与 P2FT94_KITTI09.m 逐行一致
clear all; close all; clc;

script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, '..', 'core'));

global DATASET_NAME;
DATASET_NAME = 'KITTI09Data_IMU_Fusion';

global FAST_TEST_MODE FAST_TEST_FRAMES;
FAST_TEST_MODE = false;
FAST_TEST_FRAMES = 1591;

global NLM_USE_EKF_ODO;
NLM_USE_EKF_ODO = true;

global RESULT_SUBDIR;
RESULT_SUBDIR = 'slam_results_p2ft_t94_zs';
global NLM_USE_PR PR_SIM_THRESHOLD PR_LOOP_RADIUS PR_ARC_GAP PR_MIN_GAP PR_EMB_FILE;
NLM_USE_PR = true;
PR_EMB_FILE = 'pr_embeddings.mat';   % 零样本 384-d
PR_SIM_THRESHOLD = 0.94;
PR_LOOP_RADIUS = 1e9;
PR_ARC_GAP = 50;
PR_MIN_GAP = 30;
global NLM_LOOP_CONSTRAINT NLM_SIM3_REANCHOR NLM_SIM3_WIN;
NLM_LOOP_CONSTRAINT = true;
NLM_SIM3_REANCHOR = false;
NLM_SIM3_WIN = 250;

fprintf('=== P2定解 KITTI09 (1591帧, 零样本384d, tau=0.94) ===\n');
test_imu_visual_fusion_slam;
fprintf('=== P2FT94_KITTI09_ZS 完成 ===\n');
