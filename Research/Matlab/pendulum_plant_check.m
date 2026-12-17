function result = pendulum_plant_check(csvFile)
% IP570: indirect closed-loop plant identification feasibility check.
% Base MATLAB only. Run: result = pendulum_plant_check('telemetry.csv');
% EXC must be exogenous and enter the system only through applied PWM.
% P(jw) = S_ey / S_eu. Weak coherence makes the ratio unreliable.
if nargin < 1, csvFile = 'telemetry.csv'; end
assert(isfile(csvFile),'CSV tidak ditemukan: %s',csvFile);
T = readtable(csvFile);
required = {'page','menu','seq','t_us','exc','pwm','theta_deg','pos_pct'};
assert(all(ismember(required,T.Properties.VariableNames)),'Kolom CSV tidak lengkap.');
T = T(T.page==8 & T.menu==1,:);
fs=500; L=2048; hop=L/2; threshold=0.2;
a = spectra(T,20,fs,L,hop);
b = spectra(T,30,fs,L,hop);
f=a.f; band=f>=0.75 & f<=12;
maskTheta=band & a.c(:,1)>=threshold & b.c(:,1)>=threshold & ...
    a.c(:,2)>=threshold & b.c(:,2)>=threshold & isfinite(a.G(:,1)) & isfinite(b.G(:,1));
maskCart=band & a.c(:,1)>=threshold & b.c(:,1)>=threshold & ...
    a.c(:,3)>=threshold & b.c(:,3)>=threshold & isfinite(a.G(:,2)) & isfinite(b.G(:,2));
fit=[complexFit(a.G(:,1),b.G(:,1),maskTheta),complexFit(a.G(:,2),b.G(:,2),maskCart)];
Band={'0.75-3 Hz';'3-6 Hz';'6-12 Hz';'12-20 Hz'};
limits=[0.75 3;3 6;6 12;12 20]; means=zeros(4,6);
for j=1:4
    m=f>=limits(j,1) & f<limits(j,2);
    means(j,:)=[mean(a.c(m,:),1),mean(b.c(m,:),1)];
end
summary=table(Band,means(:,1),means(:,2),means(:,3),means(:,4),means(:,5),means(:,6), ...
    'VariableNames',{'Band','EXC20_PWM','EXC20_Theta','EXC20_Cart','EXC30_PWM','EXC30_Theta','EXC30_Cart'});
disp(summary);
fprintf('Fitting EXC20: %d sampel, %d Welch segments\n',a.n,a.segments);
fprintf('Validasi EXC30: %d sampel, %d Welch segments\n',b.n,b.segments);
fprintf('Bin 0.75-12 Hz yang lolos ambang diagnostik %.2f: theta %d, cart %d\n', ...
    threshold,nnz(maskTheta),nnz(maskCart));
fprintf('Kecocokan FRF kompleks (%%, NaN = tidak cukup bin): theta %.2f, cart %.2f\n',fit);
if nnz(maskTheta)<8 || nnz(maskCart)<8
    fprintf('HASIL: belum cukup bukti untuk fitting plant independen.\n');
else
    fprintf('HASIL: kandidat data untuk fitting plant; masih perlu validasi model.\n');
end
fig=figure('Name','IP570 - Coherence EXC','Color','w');
names={'EXC ke PWM','EXC ke sudut','EXC ke posisi'};
for j=1:3
    subplot(3,1,j); plot(f,a.c(:,j),'b',f,b.c(:,j),'r'); hold on;
    plot([0.75 20],[threshold threshold],'k--'); grid on;
    xlim([0.75 20]); ylim([0 1]); ylabel('Coherence'); title(names{j});
    legend('EXC 20','EXC 30','Ambang diagnostik','Location','best');
end
xlabel('Frekuensi (Hz)');
fig2=figure('Name','IP570 - FRF plant candidate','Color','w');
mask={maskTheta,maskCart}; units={'deg/PWM','% posisi/PWM'};
for j=1:2
    subplot(2,2,2*j-1); semilogy(f,abs(a.G(:,j)),'b',f,abs(b.G(:,j)),'r'); hold on;
    plot(f(mask{j}),abs(b.G(mask{j},j)),'ko'); xlim([0.75 20]); grid on;
    ylabel(units{j}); title('Magnitudo (mentah, belum tervalidasi)'); legend('EXC 20','EXC 30','Bin lolos');
    subplot(2,2,2*j); plot(f,angle(a.G(:,j))*180/pi,'b',f,angle(b.G(:,j))*180/pi,'r');
    xlim([0.75 20]); ylim([-180 180]); grid on; ylabel('Fase (deg)'); title('Fase kandidat');
end
result=struct('fs',fs,'threshold',threshold,'train',a,'validation',b,'summary',summary, ...
    'maskTheta',maskTheta,'maskCart',maskCart,'fitPercent',fit);
folder=fileparts(csvFile); if isempty(folder), folder=pwd; end
save(fullfile(folder,'pendulum_plant_check.mat'),'result');
writetable(summary,fullfile(folder,'pendulum_plant_coherence.csv'));
saveas(fig,fullfile(folder,'pendulum_coherence.png'));
saveas(fig2,fullfile(folder,'pendulum_plant_frf.png'));
end

function out=spectra(T,amp,fs,L,hop)
S=T(abs(T.exc)==amp,:);
assert(height(S)>=L,'Data EXC %d kurang.',amp);
assert(all(diff(S.seq)==1),'Data EXC %d tidak kontigu.',amp);
assert(all(abs(diff(double(S.t_us))*1e-6-1/fs)<=0.001+1e-12),'Interval sampling tidak sesuai.');
D=double([S.exc,S.pwm,S.theta_deg,S.pos_pct]);
assert(all(isfinite(D(:))),'Data nonfinite.');
w=0.5-0.5*cos(2*pi*(0:L-1)'/L); % periodic Hann
nF=L/2+1; P=zeros(nF,4); C=complex(zeros(nF,3)); n=0;
for k=1:hop:size(D,1)-L+1
    d=D(k:k+L-1,:); d=d-mean(d,1);
    F=fft(d.*w,L,1); F=F(1:nF,:);
    P=P+abs(F).^2; C=C+conj(F(:,1)).*F(:,2:4); n=n+1;
end
P=P/n; C=C/n;
coh=abs(C).^2./(P(:,1).*P(:,2:4));
G=C(:,2:3)./C(:,1); % cross spectra ratio; scaling cancels
out=struct('f',(0:L/2)'*fs/L,'c',coh,'G',G,'n',height(S),'segments',n);
end

function fit=complexFit(a,b,m)
if nnz(m)<8 || norm(b(m))==0, fit=NaN; else, fit=100*(1-norm(a(m)-b(m))/norm(b(m))); end
end
