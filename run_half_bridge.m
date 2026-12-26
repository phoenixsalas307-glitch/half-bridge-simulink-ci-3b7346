function run_half_bridge
% Build, save, and test a switched half-bridge in MATLAB with Simulink.
% Run from any folder after adding this file's folder to the MATLAB path.

outputDir = fullfile(fileparts(mfilename('fullpath')), 'simulink_results');
if ~isfolder(outputDir)
    mkdir(outputDir);
end
mdl = 'igbt_half_bridge_r';
if bdIsLoaded(mdl)
    error('Close the loaded model %s before rebuilding.', mdl);
end
load_system('simulink');
new_system(mdl);

Ts = 0.5e-6;
T = 1e-3;
deadTime = 2e-6;
periodSamples = round(T / Ts);
halfSamples = periodSamples / 2;
deadSamples = round(deadTime / Ts);
stopTime = 0.200;

nominal = struct('Ud',100,'R',8.30,'C',1500e-6,'Rb',1e4,'Vf',0,'Ron',0);
putParameters(mdl, nominal, Ts);
set_param(mdl, 'SolverType','Fixed-step', 'Solver','FixedStepDiscrete', ...
    'FixedStep','Ts', 'StopTime',num2str(stopTime), ...
    'ReturnWorkspaceOutputs','on');

for leg = 1:2
    y = 90 + (leg - 1) * 75;
    block(mdl, 'Sources/Pulse Generator', sprintf('Gate Q%d',leg), ...
        [40 y 115 y+36], 'PulseType','Sample based','Amplitude','1', ...
        'Period',num2str(periodSamples), ...
        'PulseWidth',num2str(halfSamples-deadSamples), ...
        'PhaseDelay',num2str(deadSamples+(leg-1)*halfSamples), ...
        'SampleTime','Ts');
end
block(mdl,'Ports & Subsystems/Subsystem','Half bridge',[225 80 385 198]);
bridge = [mdl '/Half bridge'];
Simulink.SubSystem.deleteContents(bridge);
bridgeBlocks(bridge);

block(mdl,'Signal Routing/Mux','Measurements',[490 75 495 245],'Inputs','6');
block(mdl,'Sinks/Scope','Scope',[600 108 655 156]);
block(mdl,'Sinks/To Workspace','Log',[600 194 695 229], ...
    'VariableName','wave','SaveFormat','Structure With Time');

wire(mdl,'Gate Q1/1','Half bridge/1','g1');
wire(mdl,'Gate Q2/1','Half bridge/2','g2');
wire(mdl,'Gate Q1/1','Measurements/1');
wire(mdl,'Gate Q2/1','Measurements/2');
wire(mdl,'Half bridge/1','Measurements/3','uo_V');
wire(mdl,'Half bridge/2','Measurements/4','io_A');
wire(mdl,'Half bridge/3','Measurements/5','po_W');
wire(mdl,'Half bridge/4','Measurements/6','vM_V');
wire(mdl,'Measurements/1','Scope/1');
wire(mdl,'Measurements/1','Log/1');
save_system(mdl,fullfile(outputDir,[mdl '.slx']));

results(1) = testCase(mdl,nominal,Ts,T,deadTime,'Ideal_8p30',outputDir);
drop = nominal;
drop.Vf = 1.5;
results(2) = testCase(mdl,drop,Ts,T,deadTime,'Voltage_drop_8p30',outputDir);
drop.R = 7.81;
results(3) = testCase(mdl,drop,Ts,T,deadTime,'Voltage_drop_7p81',outputDir);
summary = struct2table(results);
disp(summary);
writetable(summary,fullfile(outputDir,'summary.csv'));
assert(abs(results(1).Pavg_W-300) < 0.1, 'Nominal power check failed.');

putParameters(mdl, nominal, Ts);
save_system(mdl);
open_system(mdl);
print(['-s' mdl],'-dpng',fullfile(outputDir,'simulink_model.png'));
captureWindow(mdl,fullfile(outputDir,'simulink_model_window.png'));
fprintf('Results saved in %s\n', outputDir);
end

function bridgeBlocks(sys)
% g1-g2 selects polarity, g1+g2 masks the midpoint term during dead time.
% x = vM-Ud/2. Euler update of x follows the midpoint KCL.
block(sys,'Ports & Subsystems/In1','g1',[35 54 62 70],'Port','1');
block(sys,'Ports & Subsystems/In1','g2',[35 115 62 131],'Port','2');
block(sys,'Math Operations/Sum','Polarity',[115 48 142 86],'Inputs','+-');
block(sys,'Math Operations/Sum','Any on',[115 108 142 146],'Inputs','++');
block(sys,'Math Operations/Gain','Rail and Vf',[190 49 285 86],'Gain','Ud/2-Vf');
block(sys,'Math Operations/Product','Active x',[240 111 274 152],'Inputs','2');
block(sys,'Math Operations/Sum','Load path voltage',[330 51 359 91],'Inputs','+-');
block(sys,'Math Operations/Gain','Current',[417 51 490 91],'Gain','1/(R+Ron)');
block(sys,'Math Operations/Gain','Load voltage',[546 43 613 79],'Gain','R');
block(sys,'Math Operations/Product','Load power',[655 93 688 133],'Inputs','2');
block(sys,'Math Operations/Gain','Bleeder current',[370 219 448 250],'Gain','2/Rb');
block(sys,'Math Operations/Sum','Capacitor current',[516 173 543 209],'Inputs','+-');
block(sys,'Math Operations/Gain','Euler step',[576 173 650 209],'Gain','Ts/(2*C)');
block(sys,'Math Operations/Sum','Next x',[703 173 732 209],'Inputs','++');
block(sys,'Discrete/Unit Delay','Midpoint deviation x',[765 173 835 209], ...
    'InitialCondition','0','SampleTime','Ts');
block(sys,'Sources/Constant','Bus half',[650 270 705 301],'Value','Ud/2');
block(sys,'Math Operations/Sum','Midpoint voltage',[875 244 904 280],'Inputs','++');
names = {'uo','io','po','vM'};
ys = [55 83 111 256];
for k = 1:numel(names)
    block(sys,'Ports & Subsystems/Out1',names{k},[969 ys(k) 995 ys(k)+16], ...
        'Port',num2str(k));
end
wire(sys,'g1/1','Polarity/1');
wire(sys,'g1/1','Any on/1');
wire(sys,'g2/1','Polarity/2');
wire(sys,'g2/1','Any on/2');
wire(sys,'Polarity/1','Rail and Vf/1');
wire(sys,'Rail and Vf/1','Load path voltage/1');
wire(sys,'Any on/1','Active x/1');
wire(sys,'Active x/1','Load path voltage/2');
wire(sys,'Load path voltage/1','Current/1');
wire(sys,'Current/1','Load voltage/1');
wire(sys,'Load voltage/1','uo/1');
wire(sys,'Current/1','io/1');
wire(sys,'Load voltage/1','Load power/1');
wire(sys,'Current/1','Load power/2');
wire(sys,'Load power/1','po/1');
wire(sys,'Current/1','Capacitor current/1');
wire(sys,'Bleeder current/1','Capacitor current/2');
wire(sys,'Capacitor current/1','Euler step/1');
wire(sys,'Euler step/1','Next x/1');
wire(sys,'Next x/1','Midpoint deviation x/1');
wire(sys,'Midpoint deviation x/1','Next x/2');
wire(sys,'Midpoint deviation x/1','Bleeder current/1');
wire(sys,'Midpoint deviation x/1','Active x/2');
wire(sys,'Midpoint deviation x/1','Midpoint voltage/1');
wire(sys,'Bus half/1','Midpoint voltage/2');
wire(sys,'Midpoint voltage/1','vM/1');
end

function putParameters(mdl,p,Ts)
ws = get_param(mdl,'ModelWorkspace');
names = fieldnames(p);
for k = 1:numel(names)
    assignin(ws,names{k},p.(names{k}));
end
assignin(ws,'Ts',Ts);
end

function result = testCase(mdl,p,Ts,T,deadTime,tag,outputDir)
putParameters(mdl,p,Ts);
out = sim(mdl,'ReturnWorkspaceOutputs','on');
wave = out.get('wave');
t = wave.time(:);
y = wave.signals.values;
periodSamples = round(T/Ts);
idx = numel(t)-10*periodSamples:numel(t)-1;
assert(numel(t) >= 10*periodSamples+1 && size(y,2) == 6);
assert(all(sum(y(:,1:2),2) <= 1),'Gate overlap.');
rise = find(diff(y(:,1)) > 0)+1;
f = 1/mean(diff(t(rise)));
deadPerPeriod = sum(sum(y(idx,1:2),2)==0)*Ts/10;
assert(abs(f-1/T)<1e-6 && abs(deadPerPeriod-2*deadTime)<Ts/2, ...
    'Gate frequency or dead time is incorrect.');
u = y(idx,3);
i = y(idx,4);
result = struct('Case',string(tag),'R_ohm',p.R,'Vf_V',p.Vf, ...
    'Frequency_Hz',f,'Urms_V',sqrt(mean(u.^2)), ...
    'Irms_A',sqrt(mean(i.^2)),'Pavg_W',mean(y(idx,5)), ...
    'Vmid_pp_V',max(y(idx,6))-min(y(idx,6)), ...
    'Dead_per_transition_us',deadPerPeriod*0.5e6);
writetable(array2table([t(idx),y(idx,:)],'VariableNames', ...
    {'t_s','g1','g2','uo_V','io_A','po_W','vM_V'}), ...
    fullfile(outputDir,[tag '.csv']));

windowTitle = ['MATLAB - Half bridge - ' tag];
visible = 'off';
if ~isempty(getenv('SIMULINK_CAPTURE_HELPER'))
    visible = 'on';
end
fig = figure('Visible',visible,'Name',windowTitle,'NumberTitle','off', ...
    'Color','w','Position',[60 60 1150 780]);
cleanup = onCleanup(@() close(fig));
last = numel(t)-2*periodSamples:numel(t);
ms = (t(last)-t(last(1)))*1e3;
ylabelText = {'g1 / g2','u_o (V)','i_o (A)','p_o (W)','v_M (V)'};
for k = 1:5
    subplot(5,1,k);
    if k == 1
        stairs(ms,y(last,1),'LineWidth',1.2);
        hold on;
        stairs(ms,y(last,2),'--','LineWidth',1.2);
        legend('Q1','Q2','Location','eastoutside');
        ylim([-0.15 1.15]);
        title(sprintf('%s | %.2f W | %.2f Hz',strrep(tag,'_',' '),result.Pavg_W,f));
    else
        stairs(ms,y(last,k+1),'LineWidth',1.2);
    end
    xlim([0 2]);
    ylabel(ylabelText{k});
    grid on;
end
xlabel('Time within last two periods (ms)');
print(fig,fullfile(outputDir,[tag '.png']),'-dpng','-r170');
captureWindow(windowTitle,fullfile(outputDir,[tag '_window.png']));
end

function captureWindow(windowTitle,path)
helper = getenv('SIMULINK_CAPTURE_HELPER');
if isempty(helper)
    return;
end
drawnow;
pause(1.0);
[status,diagnostic] = system(sprintf('bash "%s" "%s" "%s"',helper,windowTitle,path));
if status ~= 0
    error('Application screenshot failed: %s',diagnostic);
end
end

function block(sys,source,name,position,varargin)
add_block(['simulink/' source],[sys '/' name], ...
    'Position',position,varargin{:});
end

function wire(sys,source,dest,varargin)
lineHandle = add_line(sys,source,dest,'autorouting','on');
if ~isempty(varargin)
    set_param(lineHandle,'Name',varargin{1});
end
end
