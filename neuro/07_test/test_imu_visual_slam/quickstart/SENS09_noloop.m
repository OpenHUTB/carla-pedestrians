% SENS09_noloop.m — KITTI09, zero-shot 384-d, loop constraint disabled (tau kept at 0.94)
% This isolates what the ten-state core alone delivers on the held-out sequence.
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
RESULT_SUBDIR = 'slam_results_sens09_noloop';

global NLM_USE_PR PR_SIM_THRESHOLD PR_LOOP_RADIUS PR_ARC_GAP PR_MIN_GAP PR_EMB_FILE;
NLM_USE_PR = true;
PR_EMB_FILE = 'pr_embeddings.mat';
PR_SIM_THRESHOLD = 0.94;
PR_LOOP_RADIUS = 1e9;
PR_ARC_GAP = 50;
PR_MIN_GAP = 30;

global NLM_LOOP_CONSTRAINT NLM_SIM3_REANCHOR NLM_SIM3_WIN;
NLM_LOOP_CONSTRAINT = false;
NLM_SIM3_REANCHOR = false;
NLM_SIM3_WIN = 250;

fprintf('=== SENS09 noloop ===\n');
test_imu_visual_fusion_slam;
fprintf('=== SENS09 noloop DONE ===\n');
