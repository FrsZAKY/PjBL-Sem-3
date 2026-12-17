function result = pendulum_greybox_validate(modelFile)
% Offline measured-input replay, no toolboxes required.
% This validates numerical reproduction, NOT independent PID performance.
if nargin<1, modelFile='pendulum_greybox_candidate.mat'; end
assert(isfile(modelFile),'File MAT tidak ditemukan: %s',modelFile);
s=load(modelFile); Z=s.validation_z; u=s.validation_u(:);
A=s.A; B=s.B(:); E=s.E(:); dt=double(s.Ts); vs=s.velocity_scale;
H=double(s.horizon_samples(:)); metrics=zeros(numel(H),4);
horizon_ms=H*dt*1000;
assert(all(horizon_ms>0) && all(diff(horizon_ms)>0), ...
    'Horizon harus positif dan meningkat.');
f=@(z,q) z*A.' + q*B.' + tanh(z(:,2)/vs)*E.';
for i=1:numel(H)
    h=H(i); ix=(1:h:size(Z,1)-h)'; z=Z(ix,:);
    for j=0:h-1
        q0=u(ix+j); q1=u(ix+j+1); qm=(q0+q1)/2;
        k1=f(z,q0); k2=f(z+dt*k1/2,qm);
        k3=f(z+dt*k2/2,qm); k4=f(z+dt*k3,q1);
        z=z+dt*(k1+2*k2+2*k3+k4)/6;
    end
    y=Z(ix+h,[3 1]); yp=z(:,[3 1]); e=yp-y;
    metrics(i,:)=[sqrt(mean(e.^2,1)).*[180/pi 1000], ...
        100*(1-sqrt(sum(e.^2,1))./sqrt(sum((y-mean(y,1)).^2,1)))];
end
T=table(horizon_ms,metrics(:,1),metrics(:,2),metrics(:,3),metrics(:,4), ...
    'VariableNames',{'Horizon_ms','RMSE_deg','RMSE_mm','Fit_theta_pct','Fit_cart_pct'});
disp(T); disp('A (friction term separate):'); disp(A); disp('B:'); disp(B);
disp('Poles of A (nonlinear friction excluded):'); disp(eig(A));
fprintf('Max difference vs Python metrics: %.9g\n',max(abs(metrics(:)-s.reference_metrics(:))));
figure('Name','Grey-box validation - candidate only','Color','w');
subplot(2,1,1); semilogx(horizon_ms,metrics(:,3),'o-',horizon_ms,metrics(:,4),'s-');
grid on; xticks(horizon_ms); xticklabels(compose('%g',horizon_ms)); xlabel('Horizon (ms)'); ylabel('NRMSE fit (%)'); legend('Sudut','Cart','Location','best'); title('Filtered measured PWM replay (not closed-loop simulation)');
subplot(2,1,2); loglog(horizon_ms,metrics(:,1),'o-',horizon_ms,metrics(:,2),'s-');
grid on; xticks(horizon_ms); xticklabels(compose('%g',horizon_ms)); xlabel('Horizon (ms)'); ylabel('RMSE (deg or mm)'); legend('Sudut (deg)','Cart (mm)','Location','best');
result=struct('metrics',T,'A',A,'B',B,'E',E,'Ts',dt,'status',s.model_status);
end
