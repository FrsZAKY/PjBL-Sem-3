function result = pendulum_closedloop_test(modelFile)
% IP570: exploratory baseline closed-loop simulation, NOT validated tuning.
% Plant is the 6 Hz offline grey-box candidate. No additional dead zone
% is assumed, because effective friction is already present in the fit.
if nargin<1, modelFile='pendulum_greybox_candidate.mat'; end
assert(isfile(modelFile),'File MAT tidak ditemukan: %s',modelFile);
s=load(modelFile); A=double(s.A); B=double(s.B(:)); E=double(s.E(:));
dt=double(s.Ts); vs=double(s.velocity_scale); assert(abs(dt-.002)<1e-8);
t=(0:dt:8)'; N=numel(t); taus=[0 .010 .020];
clip=@(v,lo,hi) min(max(v,lo),hi); lpf=@(hz) 1-exp(-2*pi*hz*dt);
% V9.5 normal Balance, KP=300 KI=0 KD=10, EXC=0.
% Coordinates are deviations about an ideal centered upright equilibrium.
% Motor lag cases are hypothetical, not measured. Ideal sensors except LPFs.
scale=.555/200; rhs=@(z,u) A*z+B*u+E*tanh(z(2)/vs);
result=struct(); summary=zeros(numel(taus),5); status=cell(numel(taus),1);
figure('Name','IP570 exploratory closed-loop baseline','Color','w');
ax=gobjects(3,1);
for j=1:3, ax(j)=subplot(3,1,j); hold(ax(j),'on'); grid(ax(j),'on'); end
for c=1:numel(taus)
    tau=taus(c); z=[0;0;pi/180;0]; theta=1; omega=0; vel=0; prevPos=0;
    tilt=0; trimObs=0; trimInt=0; obsV=0; obsTh=theta; fricLP=0; applied=0;
    Y=nan(N,5); last=N; status{c}='Completed';
    for k=1:N
        pos=z(1)/scale; raw=z(3)*180/pi;
        if k>1
            old=theta; theta=theta+lpf(30)*(raw-theta);
            omega=omega+lpf(15)*((theta-old)/dt-omega);
            vel=vel+lpf(8)*((pos-prevPos)/dt-vel);
        end
        prevPos=pos;
        if abs(raw)>=40 || abs(theta)>=40 || abs(pos)>=80 || any(~isfinite(z))
            Y(k,:)=[raw,pos,NaN,theta,NaN]; last=k; status{c}='Safety limit'; break
        end
        vx=sign(vel)*max(abs(vel)-60,0);
        desired=clip(-.05*pos-.025*vel-.08*vx,-4.5,4.5);
        tilt=tilt+clip(desired-tilt,-25*dt,25*dt);
        if k>1
            vp=obsV; obsV=obsV+lpf(1)*(vel*scale-obsV);
            obsTh=obsTh+lpf(1)*(theta-obsTh); acc=(obsV-vp)/dt;
            off=clip(obsTh-atan(acc/9.81)*180/pi,-8,8);
            fast=t(k)<2.5; quiet=abs(vel)<100 && abs(omega)<100 && abs(pos)<50;
            if quiet || (fast && abs(omega)<200)
                hz=.03; if fast, hz=.15; end
                trimObs=trimObs+lpf(hz)*(off-trimObs);
                if fast || (abs(pos)<25 && abs(vel)<40)
                    trimInt=clip(trimInt-.012*pos*dt,-8,8);
                end
            end
        end
        target=tilt+clip(trimObs+trimInt,-8,8);
        pid=300*(theta-target)+10*omega;
        fricLP=fricLP+lpf(15)*(pid-fricLP);
        pwm=clip(pid+200*tanh(fricLP/50),-1023,1023);
        q=round(pwm*2047/1023)/2047;
        if tau==0, applied=q; else, applied=applied+(1-exp(-dt/tau))*(q-applied); end
        Y(k,:)=[raw,pos,pwm,theta,target];
        if k==N, break; end
        % Ideal angular impulse at t=3 s: +15 deg/s, not a measured impact.
        if abs(t(k)-3)<dt/2, z(4)=z(4)+15*pi/180; end
        k1=rhs(z,applied); k2=rhs(z+dt*k1/2,applied);
        k3=rhs(z+dt*k2/2,applied); k4=rhs(z+dt*k3,applied);
        z=z+dt*(k1+2*k2+2*k3+k4)/6;
    end
    Y=Y(1:last,:); tc=t(1:last); good=isfinite(Y(:,3));
    summary(c,:)=[tau*1000,tc(end),max(abs(Y(:,1))),max(abs(Y(:,2))),sqrt(mean(Y(good,3).^2))];
    label=sprintf('Motor lag %g ms (assumed)',tau*1000);
    for j=1:3, plot(ax(j),tc,Y(:,j),'DisplayName',label); end
    result.cases(c)=struct('tau',tau,'time',tc,'signals',Y,'status',status{c});
end
ylabel(ax(1),'Angle (deg)'); title(ax(1),'Candidate only: baseline 300/0/10, EXC=0');
ylabel(ax(2),'Cart (%)'); ylabel(ax(3),'PWM logical'); xlabel(ax(3),'Time (s)');
for j=1:3, legend(ax(j),'Location','best'); end
result.summary=table(summary(:,1),summary(:,2),summary(:,3),summary(:,4),summary(:,5),status,...
    'VariableNames',{'AssumedLag_ms','Duration_s','MaxAngle_deg','MaxCart_pct','PWM_RMS','Status'});
disp(result.summary);
fprintf('Candidate only. No hardware or PID changes justified by this simulation alone.\n');
end
