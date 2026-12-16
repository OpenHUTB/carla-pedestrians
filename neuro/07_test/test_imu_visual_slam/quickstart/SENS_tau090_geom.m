% Sensitivity run: KITTI07, tau = 0.90, lambda = 16, geometric gate ON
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
RESULT_SUBDIR = 'slam_results_sens_090_geom';

global NLM_USE_PR PR_SIM_THRESHOLD PR_LOOP_RADIUS PR_ARC_GAP PR_MIN_GAP PR_EMB_FILE;
NLM_USE_PR = true;
PR_EMB_FILE = 'pr_embeddings_ft.mat';
PR_SIM_THRESHOLD = 0.90;
PR_LOOP_RADIUS = 1e9;
PR_ARC_GAP = 50;
PR_MIN_GAP = 30;

global NLM_LOOP_CONSTRAINT NLM_SIM3_REANCHOR NLM_SIM3_WIN;
NLM_LOOP_CONSTRAINT = true;
NLM_SIM3_REANCHOR = true;
NLM_SIM3_WIN = 60;

global NLM_PGO_LAMBDA;
NLM_PGO_LAMBDA = 16;

global NLM_GEOM_GATE;
NLM_GEOM_GATE = true;

fprintf('=== SENS tau=0.90 + GEOM ===\n');
test_imu_visual_fusion_slam;
fprintf('=== SENS tau=0.90 DONE ===\n');
