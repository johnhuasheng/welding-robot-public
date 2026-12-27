function servo_build(mdl)
%SERVO_BUILD 用程序搭建关节伺服 Simulink 模型（PID / 计算力矩法 CTC 可切换）
if bdIsLoaded(mdl), close_system(mdl,0); end
if exist([mdl '.slx'],'file'), delete([mdl '.slx']); end
new_system(mdl); open_system(mdl);
set_param(mdl,'Solver','ode4','FixedStep','Ts','StopTime','Tend','SaveTime','off','SaveOutput','off','ReturnWorkspaceOutputs','on');
L = @(b) [mdl '/' b];
pos = @(x,y,w,h) [x y x+w y+h];
% ---- 参考轨迹
add_block('simulink/Sources/From Workspace',L('q_ref'),'VariableName','ref_q','Interpolate','on','OutputAfterFinalValue','Holding final value','Position',pos(30,40,70,30));
add_block('simulink/Sources/From Workspace',L('qd_ref'),'VariableName','ref_qd','Interpolate','on','OutputAfterFinalValue','Holding final value','Position',pos(30,120,70,30));
add_block('simulink/Sources/From Workspace',L('qdd_ref'),'VariableName','ref_qdd','Interpolate','on','OutputAfterFinalValue','Holding final value','Position',pos(30,200,70,30));
% ---- 误差
add_block('simulink/Math Operations/Sum',L('e'),'Inputs','+-','Position',pos(160,40,30,30));
add_block('simulink/Math Operations/Sum',L('ed'),'Inputs','+-','Position',pos(160,120,30,30));
% ---- CTC：a = qdd_ref + Kp e + Kd ed (+ Ki ∫e) ; tau = ID(q, qd, a)
add_block('simulink/Math Operations/Gain',L('KpC'),'Gain','KpC','Multiplication','Element-wise(K.*u)','Position',pos(240,30,50,30));
add_block('simulink/Math Operations/Gain',L('KdC'),'Gain','KdC','Multiplication','Element-wise(K.*u)','Position',pos(240,110,50,30));
add_block('simulink/Math Operations/Gain',L('KiC'),'Gain','KiC','Multiplication','Element-wise(K.*u)','Position',pos(240,190,50,30));
add_block('simulink/Math Operations/Sum',L('a_cmd'),'Inputs','++++','Position',pos(330,100,30,80));
add_block('robotmaniplib/Inverse Dynamics',L('Inverse Dynamics'),'Position',pos(400,90,140,100));
set_param(L('Inverse Dynamics'),'RigidBodyTree','rbt_ctrl');
% ---- PID：tau = Kp e + Ki ∫e + Kd ed
add_block('simulink/Math Operations/Gain',L('KpP'),'Gain','KpP','Multiplication','Element-wise(K.*u)','Position',pos(240,250,50,30));
add_block('simulink/Continuous/Integrator',L('Int_e'),'Position',pos(240,300,40,30));
add_block('simulink/Math Operations/Gain',L('KiP'),'Gain','KiP','Multiplication','Element-wise(K.*u)','Position',pos(310,300,50,30));
add_block('simulink/Math Operations/Gain',L('KdP'),'Gain','KdP','Multiplication','Element-wise(K.*u)','Position',pos(240,350,50,30));
add_block('simulink/Math Operations/Sum',L('tau_pid'),'Inputs','+++','Position',pos(400,290,30,60));
% ---- 切换与限幅
add_block('simulink/Sources/Constant',L('mode'),'Value','useCTC','Position',pos(470,220,40,30));
add_block('simulink/Signal Routing/Switch',L('Switch'),'Threshold','0.5','Position',pos(580,150,40,80));
add_block('simulink/Discontinuities/Saturation',L('TorqueLimit'),'UpperLimit','tauMax','LowerLimit','-tauMax','Position',pos(660,170,50,40));
% ---- 被控对象：正向动力学 + 两次积分
add_block('robotmaniplib/Forward Dynamics',L('Forward Dynamics'),'Position',pos(760,140,140,110));
set_param(L('Forward Dynamics'),'RigidBodyTree','rbt_plant');
add_block('simulink/Sources/Constant',L('Fext'),'Value','zeros(6,nBodies)','Position',pos(660,250,60,30));
add_block('simulink/Continuous/Integrator',L('Int_qdd'),'InitialCondition','qd0','Position',pos(950,180,40,30));
add_block('simulink/Continuous/Integrator',L('Int_qd'),'InitialCondition','q0','Position',pos(1040,180,40,30));
% ---- 记录
add_block('simulink/Sinks/To Workspace',L('log_q'),'VariableName','sim_q','SaveFormat','Array','Decimation','dec','Position',pos(1130,120,60,30));
add_block('simulink/Sinks/To Workspace',L('log_tau'),'VariableName','sim_tau','SaveFormat','Array','Decimation','dec','Position',pos(760,30,60,30));
add_block('simulink/Sources/Clock',L('Clock'),'Position',pos(1040,30,30,30));
add_block('simulink/Sinks/To Workspace',L('log_t'),'VariableName','sim_t','SaveFormat','Array','Decimation','dec','Position',pos(1130,30,60,30));
% ---- 连线
c = @(a,b) add_line(mdl,a,b,'autorouting','smart');
c('q_ref/1','e/1'); c('Int_qd/1','e/2'); c('qd_ref/1','ed/1'); c('Int_qdd/1','ed/2');
c('e/1','KpC/1'); c('ed/1','KdC/1'); c('qdd_ref/1','a_cmd/1'); c('KpC/1','a_cmd/2'); c('KdC/1','a_cmd/3'); c('Int_e/1','KiC/1'); c('KiC/1','a_cmd/4');
c('Int_qd/1','Inverse Dynamics/1'); c('Int_qdd/1','Inverse Dynamics/2'); c('a_cmd/1','Inverse Dynamics/3'); c('Fext/1','Inverse Dynamics/4');
c('e/1','KpP/1'); c('e/1','Int_e/1'); c('Int_e/1','KiP/1'); c('ed/1','KdP/1');
c('KpP/1','tau_pid/1'); c('KiP/1','tau_pid/2'); c('KdP/1','tau_pid/3');
c('Inverse Dynamics/1','Switch/1'); c('mode/1','Switch/2'); c('tau_pid/1','Switch/3');
c('Switch/1','TorqueLimit/1'); c('TorqueLimit/1','Forward Dynamics/3'); c('TorqueLimit/1','log_tau/1');
c('Int_qd/1','Forward Dynamics/1'); c('Int_qdd/1','Forward Dynamics/2'); c('Fext/1','Forward Dynamics/4');
c('Forward Dynamics/1','Int_qdd/1'); c('Int_qdd/1','Int_qd/1'); c('Int_qd/1','log_q/1'); c('Clock/1','log_t/1');
save_system(mdl);
end
