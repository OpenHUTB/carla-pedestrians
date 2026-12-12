% P2FT94_KITTI07_ZS.m — KITTI07 同一 tau=0.94, 嵌入换成纯零样本 384-d
% 目的: 让 07 与 09 两条真实序列在"同嵌入空间、同阈值、同参数"下并排报
clear all; close all; clc;

script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, '..', 'core'));

global DATASET_NAME;
DATASET_NAME = 'KITTI07Data_IMU_Fusion';

global FAST_TEST_MODE FAST_TEST_FRAMES;
FAST_TEST_MODE = false;
FAST_TEST_FRAMES = 1101;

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

fprintf('=== P2定解 KITTI07 (1101帧, 零样本384d, tau=0.94) ===\n');
test_imu_visual_fusion_slam;
fprintf('=== P2FT94_KITTI07_ZS 完成 ===\n');
