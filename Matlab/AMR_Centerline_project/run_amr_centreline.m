function [stats,result] = run_amr_centreline(task,noiseScale,seed,showPlot)
% run_amr_centreline   Run one course and check the true vehicle footprint.
%   run_amr_centreline                  % selected task, nominal disturbances
%   run_amr_centreline(1,0,42)          % Task 1, deterministic
%   [stats,out] = run_amr_centreline(2,1,71,false);
% Model workspace settings are overridden only for this simulation.

if nargin<2, noiseScale=1; end
if nargin<3, seed=42; end
if nargin<4, showPlot=true; end
oldDir=pwd;
restore=onCleanup(@() cd(oldDir));
cd(fileparts(mfilename('fullpath')));
model='amr_centreline';
load_system(model);
if nargin<1 || isempty(task), task=2-str2double(get_param([model '/Course'],'sw'));end
validateattributes(task,{'numeric'},{'scalar','integer','>=',1,'<=',2});
validateattributes(noiseScale,{'numeric'},{'real','finite','scalar','nonnegative'});
validateattributes(seed,{'numeric'},{'scalar','integer','>=',1,'<=',2147483000});
ws=get_param(model,'ModelWorkspace');
P=getVariable(ws,'P');
P.task_id=double(task); P.start_y=-P.lane_width/2*(task==2);
P.noise=double(noiseScale); P.seed=double(seed);
in=Simulink.SimulationInput(model);
in=in.setBlockParameter([model '/Course'],'sw',num2str(2-task));
if noiseScale~=1 || seed~=42
    in=in.setVariable('P',P,'Workspace',model);
end
in=in.setModelParameter('SimMechanicsOpenEditorOnUpdate','off');
result=sim(in);
t=result.pose.Time(:);
pose=rowsOf(result.pose); meas=rowsOf(result.measured);
wheel=rowsOf(result.wheels); plan=rowsOf(result.reference);
mode=rowsOf(result.state); sonar=rowsOf(result.idealRange);
x=pose(:,1); y=pose(:,2); yaw=pose(:,3);
c=cos(yaw); s=sin(yaw);
% Each wheel extends 14 mm beyond its centreline and one radius fore/aft.
outer=abs(y-P.axle_offset*s)+P.r*abs(s)+(P.L/2+0.014)*abs(c);
tape=P.lane_width*task/2-0.010-outer;
clearance=[NaN NaN];
expected=[0 5 6];
if task==2
    expected=0:6;
    ox=[P.obs1_x P.obs2_x]; oy=[P.obs1_y P.obs2_y];
    for k=1:2
        dx=x-ox(k); dy=y-oy(k);
        % Signed gaps on the four separating axes, using the original
        % 287 x 300 mm chassis envelope. Positive guarantees separation.
        hx=0.1435; hy=0.150; h=P.obs_half;
        gaps=[abs(dx)-h-hx*abs(c)-hy*abs(s), ...
              abs(dy)-h-hx*abs(s)-hy*abs(c), ...
              abs(dx.*c+dy.*s)-hx-h*(abs(c)+abs(s)), ...
              abs(dy.*c-dx.*s)-hy-h*(abs(c)+abs(s))];
        clearance(k)=min(max(gaps,[],2));
    end
end
sequence=mode([true;diff(mode)~=0])';
stopped=find(mode==6 & max(abs(wheel),[],2)<0.05,1);
settled=NaN; if ~isempty(stopped),settled=t(stopped);end
peak=max(abs(wheel(:)));
passed=isequal(sequence,expected) && isfinite(settled) && ...
    abs(x(end)-P.target_x)<=0.05 && x(end)>=10 && min(tape)>0 && ...
    peak<=P.max_wheel_rad_s+1e-7 && (task==1 || all(clearance>0)) && ...
    all(isfinite([pose meas wheel plan]),'all') && max(abs(wheel(end,:)))<0.05;
stats=table(task,noiseScale,seed,settled,x(end),min(tape)*1000,clearance(1)*1000,...
    clearance(2)*1000,peak,1000*sqrt(mean((y-plan(:,1)).^2)),passed,...
    'VariableNames',{'Task','Noise','Seed','Settled_s','FinalX_m','Tape_mm',...
    'Box1_mm','Box2_mm','Peak_rad_s','LateralRMS_mm','Passed'});
stats.PositionRMS_mm=1000*sqrt(mean((meas(:,2)-y).^2));
stats.YawRMS_deg=180/pi*sqrt(mean((meas(:,3)-yaw).^2));
disp(stats);
if ~passed,warning('AMR:check','Course checks failed. Inspect the trace.');end
if ~showPlot,return;end

figure('Name','AMR | Known centreline','Color','white','Position',[70 65 1160 780]);
tiledlayout(3,1,'TileSpacing','compact','Padding','compact');
nexttile;hold on;grid on
for side=[-1 1],yline(side*(task*P.lane_width/2-0.01),'k-','HandleVisibility','off');end
if task==2
    yline(0,':','HandleVisibility','off');
    for k=1:2
        rectangle('Position',[ox(k)-h oy(k)-h 2*h 2*h],'FaceColor',[0.92 0.73 0.51]);
    end
end
plot(x,meas(:,2),'Color',[0.13 0.60 0.52],'LineWidth',2.7);
plot(x,y,'Color',[0 0.36 0.58],'LineWidth',1.9);
plot(x,plan(:,1),'--','Color',[0.9 0.36 0.10],'LineWidth',1.5);
legend('Estimated centre','True centre','Reference','Location','best','Orientation','horizontal');
xlabel('Distance x (m)');ylabel('Lateral y (m)');xlim([0 10.2]);ylim([-1 1]*(task*0.20+0.05));
title(sprintf('Task %d    |    Noise scale %.2f    |    Seed %d    |    Wheel margin %.1f mm',task,noiseScale,seed,min(tape)*1000));
nexttile;grid on;hold on
plot(t,(y-plan(:,1))*1000,'LineWidth',1.55);
plot(t,(meas(:,2)-plan(:,1))*1000,'--','LineWidth',1.2);
yline(0,'k:','HandleVisibility','off');ylabel('Offset (mm)');title('Deviation from the commanded path');
legend('Actual','Estimated','Location','best','Orientation','horizontal');
nexttile;grid on;hold on
plot(t,(meas(:,3)-yaw)*180/pi,'LineWidth',1.35);
yline(0,'k:');ylabel('Heading error (deg)');xlabel('Time (s)');
end

function d=rowsOf(ts)
d=squeeze(ts.Data);
if size(d,1)~=numel(ts.Time),d=d.';end
end
