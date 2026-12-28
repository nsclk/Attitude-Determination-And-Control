function varargout = launch_3d_simulator()
% LAUNCH_3D_SIMULATOR Standalone 1-second launcher for the interactive
% 3D CubeSat ADCS Mission Control Simulator.
%
% Loads cached simulation results from results/adcs_suite_results.mat (and
% baseline truth p2/p4 from results/simulation_results.mat if not embedded
% in the suite archive) and launches the interactive 3D simulator directly
% without re-running the full ADCS pipeline or re-rendering MP4/GIF exports.
%
% Usage:
%   launch_3d_simulator                % Open interactive 3D simulator
%   anim_info = launch_3d_simulator(); % Also return anim_info & fig_handle

    project_root = fileparts(mfilename('fullpath'));
    addpath(fullfile(project_root, 'src'));
    addpath(fullfile(project_root, 'adcs'));

    suite_mat = fullfile(project_root, 'results', 'adcs_suite_results.mat');
    base_mat  = fullfile(project_root, 'results', 'simulation_results.mat');

    if exist(suite_mat, 'file') ~= 2
        error('ADCS:MissingSuiteResults', ...
            ['Cached ADCS suite results not found:\n  %s\n', ...
             'Run ''main_adcs_suite'' once first to generate the simulation dataset.'], ...
            suite_mat);
    end

    t_start = tic;
    fprintf('Loading cached ADCS mission telemetry from results/adcs_suite_results.mat...\n');

    % Check which variables exist in adcs_suite_results.mat so load is minimal & fast
    suite_vars = who('-file', suite_mat);
    req_suite  = {'cfg', 'env', 'mekf', 'ctrl'};
    has_p2     = ismember('p2', suite_vars);
    has_p4     = ismember('p4', suite_vars);

    load_list = req_suite;
    if has_p2
        load_list{end + 1} = 'p2';
    end
    if has_p4
        load_list{end + 1} = 'p4';
    end

    missing_req = req_suite(~ismember(req_suite, suite_vars));
    if ~isempty(missing_req)
        error('ADCS:IncompleteSuiteResults', ...
            'Archive %s is missing required variable(s): %s. Re-run ''main_adcs_suite''.', ...
            suite_mat, strjoin(missing_req, ', '));
    end

    S = load(suite_mat, load_list{:});
    cfg  = S.cfg;
    env  = S.env;
    mekf = S.mekf;
    ctrl = S.ctrl;

    if has_p2 && has_p4
        p2 = S.p2;
        p4 = S.p4;
    else
        if exist(base_mat, 'file') ~= 2
            error('ADCS:MissingBaselineResults', ...
                ['Baseline Problem 1-5 archive not found:\n  %s\n', ...
                 'Run ''main_adcs_suite'' or ''main_simulation'' once first.'], ...
                base_mat);
        end
        B  = load(base_mat, 'p2', 'p4');
        p2 = B.p2;
        p4 = B.p4;
    end

    % Anchor directory paths to current workspace root
    cfg.base.project_root = project_root;
    cfg.base.results_dir  = fullfile(project_root, 'results');
    cfg.adcs_fig_dir      = fullfile(cfg.base.results_dir, 'adcs_figures');

    % Launch interactive 3D Mission Control Simulator (open_window=true, export_media=false)
    anim_info = adcs_animate_3d(cfg, p2, p4, env, mekf, ctrl, true, false);

    fprintf('3D Mission Control Simulator ready in %.2f s.\n', toc(t_start));
    fprintf('Controls: [Play/Pause] | Time Slider | Speed (1x..10x) | Mode 1/2 | Camera Views | 3D Drag Rotate\n');

    if nargout > 0
        varargout{1} = anim_info;
    end
end
