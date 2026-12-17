% Run in MATLAB from the extracted directory. Plots actual saved Python
% simulation results, NOT a MATLAB/Simulink execution of the plant.
clear; clc;
s=load(fullfile(fileparts(mfilename('fullpath')),'PID_V96_results.mat'));
caseID=1; initialID=1; % 1=1 deg + 20 deg/s impulse at 3 s; 2=5 deg; 3=50 mm
figure('Name','PID V9.6 - offline candidates','Color','w');
for n=1:3
 subplot(3,1,n); hold on; grid on;
 for j=1:3
  z=s.sim_trace(:,:,j,caseID,initialID); plot(z(:,1),z(:,n+1),'LineWidth',1.1);
 end
 names={'Angle (deg)','Cart (mm)','PWM'}; ylabel(names{n});
 legend(s.labels,'Location','best');
end
xlabel('Time (s)');
figure('Name','Measured motor pulses','Color','w');
for n=1:2
 subplot(2,1,n);hold on;grid on;
 for j=1:6
  z=s.motor_trace(:,:,j);plot(z(:,1),z(:,n+1),'DisplayName',sprintf('CSV %d: %+d PWM',s.motor_summary(j,1),s.motor_summary(j,3)));
 end
 legend('Location','best');
end
subplot(2,1,1);ylabel('Relative cart (mm)');subplot(2,1,2);ylabel('Filtered velocity (mm/s)');xlabel('Time from pulse (ms)');
disp(array2table(s.gains,'VariableNames',{'KP','KD','PKP','PKD','PKI','FRIC'}));
disp(s.model_status);
