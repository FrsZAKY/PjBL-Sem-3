function model = pendulum_identifikasi(csvFile)
% IP570 V9.1: local empirical ARX(2,2), one input, two outputs (SIMO).
% Usage: pendulum_identifikasi('telemetry.csv')
% Base MATLAB only. No System Identification Toolbox required.
% Recorded PWM is an input. This is NOT an independently identified plant.
if nargin < 1
    csvFile = 'telemetry.csv';
end
assert(isfile(csvFile), 'CSV tidak ditemukan: %s', csvFile);
T = readtable(csvFile);
required = {'page','menu','seq','t_us','exc','theta_deg','pos_pct','pwm'};
assert(all(ismember(required,T.Properties.VariableNames)), ...
    'Kolom CSV tidak sesuai format telemetry IP570.');
T = T(T.page == 8 & T.menu == 1,:);
Ts = 0.010;
train = makeBlock(T,20);
test = makeBlock(T,30);
base = T(abs(T.exc)==0,:);
fprintf('Balance: EXC 0 = %d, EXC 20 = %d, EXC 30 = %d sampel asli.\n', ...
    height(base),sum(abs(T.exc)==20),sum(abs(T.exc)==30));
fprintf('Data 100 Hz: fitting = %d, validasi = %d.\n',size(train,1),size(test,1));
% Center both sets using TRAINING means only.
mu = mean(train,1);
tr = train-mu;
te = test-mu;
[X,Y] = regression(tr);
W = X\Y;
A1 = W(1:2,:)'; A2 = W(3:4,:)';
B1 = W(5,:)'; B2 = W(6,:)';
fprintf('\nTs = %.3f s\n',Ts);
fprintf('Offset [theta deg, cart %%, PWM logis]:\n'); disp(mu);
fprintf('A1 =\n'); disp(A1); fprintf('A2 =\n'); disp(A2);
fprintf('B1 =\n'); disp(B1); fprintf('B2 =\n'); disp(B2);
% Predictor using past measured output; no fitting on EXC 30.
[V,Ytest] = regression(te);
oneStep = V*W;
[s1,r1] = metrics(Ytest,oneStep);
% Nonoverlapping horizon prediction, initialized from measured outputs.
[p10,y10,persist10] = horizon(te,W,10);
[p100,y100,persist100] = horizon(te,W,100);
[s10,r10] = metrics(y10,p10);
[s100,r100] = metrics(y100,p100);
% Free-run: only the first two outputs are initialized from measurements.
% Future recorded PWM is known; this is input-output replay, not autonomous PID simulation.
N = size(te,1);
free = zeros(N,2);
free(1:2,:) = te(1:2,1:2);
for k = 3:N
    free(k,:) = [free(k-1,:),free(k-2,:),te(k-1,3),te(k-2,3)]*W;
end
[sfree,rfree] = metrics(te(3:end,1:2),free(3:end,:));
[sp10,~] = metrics(y10,persist10);
[sp100,~] = metrics(y100,persist100);
Method = {'10 ms (one-step)';'100 ms';'1 s';'Free-run'};
FitTheta = [s1(1);s10(1);s100(1);sfree(1)];
FitCart = [s1(2);s10(2);s100(2);sfree(2)];
RMSETheta = [r1(1);r10(1);r100(1);rfree(1)];
RMSECart = [r1(2);r10(2);r100(2);rfree(2)];
validation = table(Method,FitTheta,FitCart,RMSETheta,RMSECart);
fprintf('\nVALIDASI EXC 30 (fit %%, RMSE deg dan %% posisi)\n'); disp(validation);
fprintf('Baseline hold-last fit (100 ms): theta %.2f%%, cart %.2f%%\n',sp10);
fprintf('Baseline hold-last fit (1 s): theta %.2f%%, cart %.2f%%\n',sp100);
poles = eig([A1 A2;eye(2) zeros(2)]);
fprintf('Pole model ARX empiris (bukan pole plant fisik):\n'); disp(poles);
% Restore offsets for comparison with actual physical measurements.
t = (0:N-1)'*Ts;
actual = te(:,1:2)+mu(1:2);
pred1 = oneStep+mu(1:2);
predFree = free+mu(1:2);
fig = figure('Name','Validasi model IP570 - EXC 30','Color','w');
subplot(3,1,1);
plot(t,actual(:,1),'k',t(3:end),pred1(:,1),'b--',t,predFree(:,1),'r-');
xlim([0 min(10,t(end))]); grid on; ylabel('Sudut (deg)');
legend('Aktual','One-step','Free-run','Location','best');
title('EXC 30: 10 detik pertama, data tidak digunakan untuk fitting');
subplot(3,1,2);
plot(t,actual(:,2),'k',t(3:end),pred1(:,2),'b--',t,predFree(:,2),'r-');
xlim([0 min(10,t(end))]); grid on; ylabel('Posisi cart (%)');
legend('Aktual','One-step','Free-run','Location','best');
subplot(3,1,3);
plot(t,test(:,3),'Color',[0.2 0.5 0.3]); grid on;
xlim([0 min(10,t(end))]); ylabel('PWM logis'); xlabel('Waktu (s)');
figure('Name','Free-run - seluruh EXC 30','Color','w');
subplot(2,1,1); plot(t,actual(:,1),'k',t,predFree(:,1),'r'); grid on;
ylabel('Sudut (deg)'); legend('Aktual','Prediksi');
title('Free-run menggunakan PWM aktual, tanpa reset output');
subplot(2,1,2); plot(t,actual(:,2),'k',t,predFree(:,2),'r'); grid on;
ylabel('Posisi (%)'); xlabel('Waktu (s)'); legend('Aktual','Prediksi');
figure('Name','Fit validasi menurut horizon','Color','w');
bar([FitTheta FitCart]); grid on; ylabel('NRMSE fit (%)');
set(gca,'XTick',1:4,'XTickLabel',Method); legend('Sudut','Posisi','Location','best');
model = struct('Ts',Ts,'A1',A1,'A2',A2,'B1',B1,'B2',B2, ...
    'offset',mu,'poles',poles,'validation',validation, ...
    'description','Local closed-loop ARX predictor, recorded PWM input');
folder = fileparts(csvFile);
if isempty(folder), folder = pwd; end
save(fullfile(folder,'pendulum_model_matlab.mat'),'model');
writetable(validation,fullfile(folder,'pendulum_validation_matlab.csv'));
saveas(fig,fullfile(folder,'pendulum_validation_matlab.png'));
fprintf('\nModel, tabel validasi, dan grafik disimpan di %s\n',folder);
fprintf('Catatan: model prediksi closed-loop bukan plant open-loop terverifikasi.\n');
end

function a = makeBlock(T,amp)
S = T(abs(T.exc)==amp,:);
assert(height(S)>=1000,'Sampel EXC %d tidak cukup.',amp);
assert(all(diff(S.seq)==1),'EXC %d tidak kontigu.',amp);
assert(all(abs(diff(S.t_us)*1e-6-0.002)<=0.001+1e-12), ...
    'Interval data tidak sesuai 500 Hz.');
raw = [S.theta_deg,S.pos_pct,S.pwm];
assert(all(isfinite(raw(:))),'Data tidak finite.');
n = floor(size(raw,1)/5);
a = zeros(n,3);
for j=1:3
    a(:,j) = mean(reshape(raw(1:5*n,j),5,n),1)';
end
end

function [X,Y] = regression(a)
X = [a(2:end-1,1:2),a(1:end-2,1:2),a(2:end-1,3),a(1:end-2,3)];
Y = a(3:end,1:2);
end

function [fit,rmse] = metrics(actual,pred)
e = actual-pred;
rmse = sqrt(mean(e.^2,1));
fit = 100*(1-sqrt(sum(e.^2,1))./sqrt(sum((actual-mean(actual,1)).^2,1)));
end

function [p,y,persistence] = horizon(a,W,h)
s = (3:h:size(a,1)-h)';
y1 = a(s-1,1:2); y2 = a(s-2,1:2);
persistence = y1;
for k=0:h-1
    p = [y1,y2,a(s+k-1,3),a(s+k-2,3)]*W;
    y2 = y1; y1 = p;
end
y = a(s+h-1,1:2);
end
