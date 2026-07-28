clear all; clc; close all;

%% 核心参数初始化
h = 0.001;
t_start = 0;
t_end = 30;
t = t_start:h:t_end;
T = length(t);

% 状态初始化
x = zeros(2, T); x(:,1) = [0.03; 0.01];
hat_x = zeros(2, T); hat_x(:,1) = [0.02; 0.005];
e = zeros(2, T); e(:,1) = x(:,1) - hat_x(:,1);

% 自适应参数
Wc1 = ones(6, T);
Wa1 = ones(6, T);
Wc2 = ones(36, T);
Wa2 = ones(36, T);
Wx1 = ones(6, T);
Wx2 = ones(36, T);

% 规定性能相关
psi1 = zeros(1, T);
D = zeros(1, T);
dotD = zeros(1, T);
s1 = zeros(1, T);
s2 = zeros(1, T);

% 控制输入
u = zeros(1, T);
u_attacked = zeros(1, T);

% 模糊基函数
sigma_rbf = 1.8;
Bs1 = zeros(6, T);
Bs2 = zeros(36, T);
Sx1 = zeros(6, T);
Sx2 = zeros(36, T);

% 参考轨迹
yr = @(t) sin(t);
dyr = @(t) cos(t);
ddyr = @(t) -sin(t);

%% 文档核心参数
% 规定性能参数
q10 = 1.5;
q1inf = 0.55;
w = 0.6;

% Actor-Critic更新率
zeta_c1 = 1.5;
zeta_c2 = 1.5;
zeta_a1 = 80;
zeta_a2 = 80;
zeta_x1 = 635;
zeta_x2 = 635;
m_x1 = 1.8;
m_x2 = 1.8;
yita1_a = 19;
yita1_s = 19;
yita2_a = 50;
yita2_s = 50;

% 状态估计器参数
K = [280; 385];
R = [-K(1), 1; -K(2), 0];
m_a = [30; 30];
m_s = [30; 30];
gamma_obs = 80;
sigma_obs_a = 15;
sigma_obs_s = 15;

% 命令滤波器参数
tau1 =4.5;

% 观测器相关变量
P_a = eye(2);
P_s = eye(2);
I1 = [1; 0];
S_a = zeros(6, T);
S_b = zeros(6, T);
hat_Wa = zeros(6, T);
hat_Wb = zeros(6, T);

hat_Wap = zeros(2, T);
hat_Wsp = zeros(2, T);
gamma_obs_ap = 2;
gamma_obs_sp = 2;
sigma_obs_ap = 2;
sigma_obs_sp = 2;

S_ap = zeros(2, T);
S_sp = zeros(2, T);

%% 马尔可夫跳变参数
N_mode = 2;
mode = 1;
modes = ones(1, T);
pi_gen = [-0.5, 0.5; 0.3, -0.3];
P_trans = eye(N_mode) + pi_gen*h;
P_trans(P_trans < 0) = 0;
P_trans = P_trans ./ sum(P_trans, 2);

% 非建模动力学
xi = 5;

%% DoS攻击参数
attack_intervals = [];
attack_count = 0;
attack_max_num =8;
T_off_min = 5;
T_off_max = 8;
T_on_min = 0.5;
T_on_max = 1;

% 攻击标记
sigma_attack = zeros(1, T);

% 攻击期输出y^a
y_a = zeros(1, T);

% 生成攻击时段
current_time = t_start;
while current_time < t_end && attack_count < attack_max_num
    % 休眠期
    T_off_rand = T_off_min + (T_off_max - T_off_min)*rand();
    attack_start = current_time + T_off_rand;
    
    if attack_start >= t_end
        break;
    end
    
    % 攻击期
    T_on_rand = T_on_min + (T_on_max - T_on_min)*rand();
    attack_end = attack_start + T_on_rand;
    
    if attack_end > t_end
        attack_end = t_end;
    end
    
    % 记录攻击区间
    attack_intervals = [attack_intervals; attack_start, attack_end];
    attack_count = attack_count + 1;
    
    % 标记攻击期
    idx_start = find(t >= attack_start, 1);
    idx_end = find(t <= attack_end, 1, 'last');
    
    if ~isempty(idx_start) && ~isempty(idx_end)
        sigma_attack(idx_start:idx_end) = 1;
    end
    
    current_time = attack_end;
end

% 在生成攻击时段后计算性能边界D(t)
for n = 1:T
    D(n) = (q10 - q1inf)*exp(-w*t(n)) + q1inf;
end

%% 性能指标
J1 = zeros(1, T);
J2 = zeros(1, T);

%% 主仿真循环
r1 = hat_x(2,1);
dot_r1 = 0;

% 冻结观测值
hat_x_frozen = zeros(2, T);
hat_x_frozen(:,1) = hat_x(:,1);

for n = 1:T-1
    % 调试输出
    if mod(n, 1000) == 0
        fprintf('t=%.2f, mode=%d, attack=%d, x1=%.4f, hat_x1=%.4f\n', ...
                t(n), mode, sigma_attack(n), x(1,n), hat_x(1,n));
    end
    
    % 1. 马尔可夫模式更新
    mode = randsample(1:N_mode, 1, true, P_trans(mode, :));
    modes(n+1) = mode;
    
    % 2. 规定性能函数计算（D(t)已经在循环外计算）
    dotD(n) = (q10 - q1inf)*(-w)*exp(-w*t(n));
    s1(n) = x(1,n) - yr(t(n));
    
    % 对数误差变换Ψ1
    denom = D(n)^2 - s1(n)^2;
    psi1(n) = log((D(n) - s1(n))/(D(n) + s1(n)));
    
    % Ψ1的导数项
    gamma1 = (2*s1(n)*dotD(n))/denom;
    v1 = (-2*D(n))/denom;
    
    % 3. 模糊基函数计算
    % 3.1 攻击期基函数S_a
    kk = 1;
    for xi1 = -2:0.8:2
        S_a(kk,n) = exp(-(hat_x(1,n)-xi1)^2/(2*sigma_rbf^2))* exp(-(hat_x(2,n)-xi1)^2/(2*sigma_rbf^2));
        kk = kk+1;
    end
    S_a_sum = sum(S_a(:,n));
        S_a(:,n) = S_a(:,n)/S_a_sum;

    
    % 3.2 休眠期基函数S_b
    kk = 1;
    for xi1 = -2:0.8:2
        S_b(kk,n) = exp(-(hat_x(1,n)-xi1)^2/(2*sigma_rbf^2))* exp(-(hat_x(2,n)-xi1)^2/(2*sigma_rbf^2));
        kk = kk+1;
    end
    S_b_sum = sum(S_b(:,n));
        S_b(:,n) = S_b(:,n)/S_b_sum;
    
    % 3.3 攻击期第二个基函数S_ap
    S_ap(1,n) = exp(-(x(1,n)^2)/(2*sigma_rbf^2));
    S_ap(2,n) = exp(-(x(2,n)^2)/(2*sigma_rbf^2));
    
    % 3.4 休眠期第二个基函数S_sp
    S_sp(1,n) = exp(-(x(1,n)^2)/(2*sigma_rbf^2));
    S_sp(2,n) = exp(-(x(2,n)^2)/(2*sigma_rbf^2));
    
    % 3.5 Bs1基函数
    kk = 1;
    for xi1 = -2:0.8:2
        Bs1(kk,n) = exp(-(psi1(n) - xi1)^2/(2*sigma_rbf^2));
        kk = kk + 1;
    end
    Bs1_sum = sum(Bs1(:,n));
        Bs1(:,n) = Bs1(:,n)/Bs1_sum;
    
    % 3.6 Sx1基函数
    kk = 1;
    for xi1 = -2:0.8:2
        Sx1(kk,n) = exp(-(x(1,n) - xi1)^2/(2*sigma_rbf^2));
        kk = kk + 1;
    end
    Sx1_sum = sum(Sx1(:,n));
        Sx1(:,n) = Sx1(:,n)/Sx1_sum;

    
    % 3.7 Bs2基函数
    kk = 1;
    for xi1 = -2:0.8:2
        for xi2 = -2:0.8:2
            Bs2(kk,n) = exp(-(psi1(n) - xi1)^2/(2*sigma_rbf^2))* exp(-(s2(n) - xi2)^2/(2*sigma_rbf^2));
            kk = kk + 1;
        end
    end
    Bs2_sum = sum(Bs2(:,n));
        Bs2(:,n) = Bs2(:,n)/Bs2_sum;
    
    % 3.8 Sx2基函数
    kk = 1;
    for xi1 = -2:0.8:2
        for xi2 = -2:0.8:2
            Sx2(kk,n) = exp(-(x(1,n) - xi1)^2/(2*sigma_rbf^2)) * exp(-(x(2,n) - xi2)^2/(2*sigma_rbf^2));
            kk = kk + 1;
        end
    end
    Sx2_sum = sum(Sx2(:,n));
        Sx2(:,n) = Sx2(:,n)/Sx2_sum;
    
    % 4. 状态估计器更新
    is_attack = sigma_attack(n) == 1;
    
    % 确定输出y^a
    if is_attack
        % 攻击期：使用攻击前最后一个正常测量值
        last_normal_idx = find(sigma_attack(1:n) == 0, 1, 'last');
        if ~isempty(last_normal_idx)
            y_a(n) = x(1, last_normal_idx);
            % 保存冻结观测值
            if n == last_normal_idx + 1  % 攻击刚开始
                hat_x_frozen(:, n) = hat_x(:, last_normal_idx);
            else
                hat_x_frozen(:, n) = hat_x_frozen(:, n-1);
            end
        else
            y_a(n) = x(1, 1);
            hat_x_frozen(:, n) = hat_x(:, 1);
        end
    else
        % 休眠期：使用当前测量值
        y_a(n) = x(1, n);
        hat_x_frozen(:, n) = hat_x(:, n);
    end
    
    % 观测器更新
    term_RK = R*hat_x(:,n) + K*y_a(n);
    term_f1 = Wx1(:,n)'*Sx1(:,n);
    term_f2 = Wx2(:,n)'*Sx2(:,n);
    
    if is_attack
        % 攻击期：观测误差使用y_a(n) - hat_x_frozen(1,n)
        obs_error = y_a(n) - hat_x_frozen(1,n);
        e1_a = y_a(n) - hat_x_frozen(1,n);
        
        % 观测器在攻击期冻结
        hat_x(:, n+1) = hat_x_frozen(:, n);
        
        % 攻击期自适应律
        dot_hat_Wa = -2*gamma_obs * e1_a * (I1(1)*P_a(1,1)*S_a(:,n)) + sigma_obs_a*hat_Wa(:,n);
        hat_Wa(:,n+1) = hat_Wa(:,n) + h*dot_hat_Wa;
        
        dot_hat_Wap = gamma_obs_ap * e(:,n)' * S_ap(:,n) - gamma_obs_ap * sigma_obs_ap * hat_Wap(:,n);
        hat_Wap(:,n+1) = hat_Wap(:,n) + h*dot_hat_Wap;
        
        % 休眠期权重保持不变
        hat_Wb(:,n+1) = hat_Wb(:,n);
        hat_Wsp(:,n+1) = hat_Wsp(:,n);
        
        % 标识符权重在攻击期衰减
        dot_Wx1 = -m_x1*Wx1(:,n);
        Wx1(:,n+1) = Wx1(:,n) + h*dot_Wx1;
        
        dot_Wx2 = -m_x2*Wx2(:,n);
        Wx2(:,n+1) = Wx2(:,n) + h*dot_Wx2;
    else
        % 休眠期：正常观测器更新
        obs_error = y_a(n) - hat_x(1,n);
        e1_s = x(1,n) - hat_x(1,n);
        
        % 休眠期状态估计器
        dot_hat_x1 = term_RK(1) + term_f1 - m_s(1)*obs_error;
        dot_hat_x2 = term_RK(2) + u(n) + term_f2 - m_s(2)*obs_error;
        
        % 更新估计状态
        hat_x(1,n+1) = hat_x(1,n) + h*dot_hat_x1;
        hat_x(2,n+1) = hat_x(2,n) + h*dot_hat_x2;
        
        % 休眠期自适应律
        dot_hat_Wb = -2*gamma_obs * e1_s * (I1(1)*P_s(1,1)*S_b(:,n)) + sigma_obs_s*hat_Wb(:,n);
        hat_Wb(:,n+1) = hat_Wb(:,n) + h*dot_hat_Wb;
        
        dot_hat_Wsp = gamma_obs_sp * e(:,n)' * S_sp(:,n) - gamma_obs_sp * sigma_obs_sp * hat_Wsp(:,n);
        hat_Wsp(:,n+1) = hat_Wsp(:,n) + h*dot_hat_Wsp;
        
        % 攻击期权重保持不变
        hat_Wa(:,n+1) = hat_Wa(:,n);
        hat_Wap(:,n+1) = hat_Wap(:,n);
        
        % 标识符权重更新
        dot_Wx1 = zeta_x1*psi1(n)*Sx1(:,n) - m_x1*Wx1(:,n);
        Wx1(:,n+1) = Wx1(:,n) + h*dot_Wx1;
        
        dot_Wx2 = zeta_x2*s2(n)*Sx2(:,n) - m_x2*Wx2(:,n);
        Wx2(:,n+1) = Wx2(:,n) + h*dot_Wx2;
    end
    
    % 计算估计误差
    e(:,n+1) = x(:,n) - hat_x(:,n);
    
    % 5. Backstepping Step1：虚拟控制器α1
    if is_attack
        alpha1 = -yita1_a*v1*psi1(n) + dyr(t(n)) - term_f1 + m_a(1)*obs_error - (v1*psi1(n))/4 - gamma1/v1 - 0.5*Wa1(:,n)'*Bs1(:,n);
    else
        alpha1 = -yita1_s*v1*psi1(n) + dyr(t(n)) - term_f1 - (7*v1*psi1(n))/4 - gamma1/v1 - 0.5*Wa1(:,n)'*Bs1(:,n);
    end
    
    % 命令滤波器
    dot_r1 = -tau1*(hat_x(2,n) - alpha1);
    r1 = hat_x(2,n) + h*dot_r1;
    s2(n) = hat_x(2,n) - r1;
    
    % 6. Critic1权重更新
    dot_Wc1 = -zeta_c1 * Bs1(:,n)*Bs1(:,n)' * Wc1(:,n);
    Wc1(:,n+1) = Wc1(:,n) + h*dot_Wc1;
    
    % 7. Actor1权重更新
    dot_Wa1 = -Bs1(:,n)*Bs1(:,n)' * (zeta_a1*(Wa1(:,n)-Wc1(:,n)) + zeta_c1*Wc1(:,n));
    Wa1(:,n+1) = Wa1(:,n) + h*dot_Wa1;
    
    % 8. Backstepping Step2：实际控制器u
    if is_attack
        u(n) = -yita2_a*s2(n) + dot_r1 - term_f2 + m_a(2)*obs_error - s2(n)/4 - 0.5*Wa2(:,n)'*Bs2(:,n) - psi1(n);
    else
        u(n) = -yita2_s*s2(n) + dot_r1 - term_f2 - 5*s2(n)/4 - 0.5*Wa2(:,n)'*Bs2(:,n) - psi1(n);
    end
    
    % 9. Critic2权重更新
    dot_Wc2 = -zeta_c2 * Bs2(:,n)*Bs2(:,n)' * Wc2(:,n);
    Wc2(:,n+1) = Wc2(:,n) + h*dot_Wc2;
    
    % 10. Actor2权重更新
    dot_Wa2 = -Bs2(:,n)*Bs2(:,n)' * (zeta_a2*(Wa2(:,n)-Wc2(:,n)) + zeta_c2*Wc2(:,n));
    Wa2(:,n+1) = Wa2(:,n) + h*dot_Wa2;
    
    % 11. 性能指标计算
    J1(n) = psi1(n)^2 + alpha1^2;
    J2(n) = s2(n)^2 + u(n)^2;
    
    % 12. 非建模动力学更新
    xi_dot = -0.1*xi + 0.2*x(1,n)^2*sin(x(2,n));
    xi = xi + xi_dot*h;
    
    % 13. 系统真实状态更新
    if mode == 1
        f_eta = x(1,n)^2;
    else
        f_eta = (1 - exp(-x(2,n)))/(1 + exp(-x(2,n)));
    end
    
    dot_x1 = x(2,n);
    dot_x2 = f_eta + u(n) + 0.1*x(1,n)*xi*sin(t(n));
    x(:,n+1) = x(:,n) + h*[dot_x1; dot_x2];
    
    % 边界检查
    if any(isnan(x(:,n+1))) || any(isinf(x(:,n+1)))
        error('状态发散 at n=%d, t=%.2f', n, t(n));
    end
end

% 计算最后一个时间步的性能指标
J1(T) = psi1(T-1)^2 + alpha1^2;
J2(T) = s2(T-1)^2 + u(T-1)^2;

%% 仿真结果绘图

%% 图片1: x1(t)与参考轨迹
figure(1);
nude_purple = [80, 153, 204]/255;
plot(t, x(1,:), 'r-', 'LineWidth', 2, 'DisplayName', '$x_1(t)$');
hold on;
plot(t, yr(t), 'm--', 'LineWidth', 2, 'DisplayName', '$y_r(t)$');
y_lim = ylim;
y_ext = [y_lim(1) - 500, y_lim(2) + 500]; 
for i = 1:size(attack_intervals,1)
    patch([attack_intervals(i,1), attack_intervals(i,2), attack_intervals(i,2), attack_intervals(i,1)], ...
          [y_ext(1), y_ext(1), y_ext(2), y_ext(2)], nude_purple, ...
          'FaceAlpha', 0.4, 'EdgeColor', 'none'); 
end
ylim(y_ext);
legend({'$x_1$', '$y_r$'}, 'Location', 'best', 'Interpreter', 'latex', 'FontSize', 10);
xlabel('Time (second)', 'FontSize', 10);
grid on;


figure(2);
% ----- 子图1：x1(t) 与 hat_x1(t) -----
subplot(2,1,1);
plot(t, x(1,:), 'b-', 'LineWidth', 2, 'DisplayName', '$x_1(t)$');
hold on;
plot(t, hat_x(1,:), 'r--', 'LineWidth', 2, 'DisplayName', '$\hat{x}_1(t)$');
y_lim = ylim;
y_ext = [y_lim(1) - 500, y_lim(2) + 500];
for i = 1:size(attack_intervals,1)
    patch([attack_intervals(i,1), attack_intervals(i,2), attack_intervals(i,2), attack_intervals(i,1)], ...
          [y_ext(1), y_ext(1), y_ext(2), y_ext(2)], nude_purple, ...
          'FaceAlpha', 0.4, 'EdgeColor', 'none');  
end
ylim(y_ext);
legend({'$x_1$', '$\hat{x}_1$'}, ...
       'Location', 'best', 'Interpreter', 'latex', 'FontSize', 10);
   grid on;
% ----- 子图2：x2(t) 与 hat_x2(t) -----
subplot(2,1,2);
plot(t, x(2,:), 'b-', 'LineWidth', 2, 'DisplayName', '$x_2(t)$');
hold on;
plot(t, hat_x(2,:), 'g--', 'LineWidth', 2, 'DisplayName', '$\hat{x}_2(t)$');
y_lim = ylim;
y_ext = [y_lim(1) - 500, y_lim(2) + 500];
for i = 1:size(attack_intervals,1)
    patch([attack_intervals(i,1), attack_intervals(i,2), attack_intervals(i,2), attack_intervals(i,1)], ...
          [y_ext(1), y_ext(1), y_ext(2), y_ext(2)], nude_purple, ...
          'FaceAlpha', 0.4, 'EdgeColor', 'none');  
end
ylim(y_ext);
legend({'$x_2$', '$\hat{x}_2$'}, ...
       'Location', 'best', 'Interpreter', 'latex', 'FontSize', 10);
xlabel('Time (second)', 'FontSize', 10);
grid on;


%% 图片3: 估计误差e1(t)和e2(t) - 添加规定性能边界D(t)
figure(3);
nude_purple = [80, 153, 204]/255;
plot(t, D, 'k:', 'LineWidth', 2);
hold on;
plot(t, -D, 'k:', 'LineWidth', 2);
plot(t, s1, 'r-', 'LineWidth', 2, 'DisplayName', '$s_1(t)$');
plot(t, s2, 'b--', 'LineWidth', 2, 'DisplayName', '$s_2(t)$');
y_lim = ylim;
y_ext = [y_lim(1) - 5, y_lim(2) + 5];  
for i = 1:size(attack_intervals,1)
    patch([attack_intervals(i,1), attack_intervals(i,2), attack_intervals(i,2), attack_intervals(i,1)], ...
          [y_ext(1), y_ext(1), y_ext(2), y_ext(2)], nude_purple, ...
          'FaceAlpha', 0.4, 'EdgeColor', 'none');  
end
ylim(y_ext);
legend({'$D$','$-D$','$s_1$', '$s_2$'}, ...
       'Location', 'best', 'Interpreter', 'latex', 'FontSize', 10);
xlabel('Time (second)', 'FontSize', 10);
grid on;


%% 图片4: 规定性能对数误差$\Psi_1(t)$
figure(4);
plot(t(1:T-1), psi1(1:T-1), 'k-', 'LineWidth', 2);
y_lim = ylim;
y_ext = [y_lim(1) - 500, y_lim(2) + 500];
for i = 1:size(attack_intervals,1)
    patch([attack_intervals(i,1), attack_intervals(i,2), attack_intervals(i,2), attack_intervals(i,1)], ...
          [y_ext(1), y_ext(1), y_ext(2), y_ext(2)], nude_purple, ...
          'FaceAlpha', 0.4, 'EdgeColor', 'none');   
end
ylim(y_ext);
legend({'$\psi$'}, ...
       'Location', 'best', 'Interpreter', 'latex', 'FontSize', 10);
xlabel('Time (second)', 'FontSize', 10);
grid on;

%% 图片5: 控制输入u(t)
figure(5);
plot(t(1:T-1), u(1:T-1), 'c-', 'LineWidth', 2);
y_lim = ylim;
y_ext = [y_lim(1) - 500, y_lim(2) + 500];  % 扩展0.5
for i = 1:size(attack_intervals,1)
    patch([attack_intervals(i,1), attack_intervals(i,2), attack_intervals(i,2), attack_intervals(i,1)], ...
          [y_ext(1), y_ext(1), y_ext(2), y_ext(2)], nude_purple, ...
          'FaceAlpha', 0.4, 'EdgeColor', 'none'); 
end
ylim(y_ext);
legend({'$u$'}, ...
       'Location', 'best', 'Interpreter', 'latex', 'FontSize', 10);
xlabel('Time (second)', 'FontSize', 10);
grid on;

%% 图片6: 马尔可夫跳变模式
figure(6);
stairs(t, modes, 'k-', 'LineWidth', 2);
y_lim = ylim;
y_ext = [y_lim(1) - 50, y_lim(2) + 50]; 
for i = 1:size(attack_intervals,1)
    patch([attack_intervals(i,1), attack_intervals(i,2), attack_intervals(i,2), attack_intervals(i,1)], ...
          [y_ext(1), y_ext(1), y_ext(2), y_ext(2)], nude_purple, ...
          'FaceAlpha', 0.4, 'EdgeColor', 'none');  
end
ylim(y_ext);
xlabel('Time (second)', 'FontSize', 14);
ylim([0.5, N_mode+0.5]);
yticks(1:N_mode);
grid on;

%% 图片7: HJB性能指标J1(t)和J2(t)合并图
figure(7);
% 子图1: J1(t)
subplot(2,1,1);
plot(t(1:T-1), J1(1:T-1), 'b-', 'LineWidth', 2, 'DisplayName', '$J_1(t)$');
y_lim = ylim;
y_ext = [y_lim(1) - 50000, y_lim(2) + 50000]; 
for i = 1:size(attack_intervals,1)
    patch([attack_intervals(i,1), attack_intervals(i,2), attack_intervals(i,2), attack_intervals(i,1)], ...
          [y_ext(1), y_ext(1), y_ext(2), y_ext(2)], nude_purple, ...
          'FaceAlpha', 0.4, 'EdgeColor', 'none');  
end
ylim(y_ext);
legend({'$J_1 = \Psi_1^2 + \alpha_1^2$'}, ...
       'Interpreter', 'latex', 'Location', 'best');
grid on;
subplot(2,1,2);
plot(t(1:T-1), J2(1:T-1), 'r-', 'LineWidth', 2, 'DisplayName', '$J_2(t)$');
y_lim = ylim;
y_ext = [y_lim(1) - 50000, y_lim(2) + 5000]; 
for i = 1:size(attack_intervals,1)
    patch([attack_intervals(i,1), attack_intervals(i,2), attack_intervals(i,2), attack_intervals(i,1)], ...
          [y_ext(1), y_ext(1), y_ext(2), y_ext(2)], nude_purple, ...
          'FaceAlpha', 0.4, 'EdgeColor', 'none');  
end
ylim(y_ext);
xlabel('Time (second)', 'FontSize', 10);
legend({'$J_2= z_2^2 + u^2$'}, ...
       'Interpreter', 'latex', 'Location', 'best');
grid on;


%% 性能指标输出
fprintf('\n=== 仿真性能指标 ===\n');
fprintf('仿真时间：%.1f秒，采样点数：%d\n', t_end, T);
fprintf('DoS攻击次数：%d\n', attack_count);
fprintf('攻击期总时长：%.2f秒\n', sum(sigma_attack)*h);
fprintf('x1(t)最大幅值：%.4f\n', max(abs(x(1,:))));
fprintf('x2(t)最大幅值：%.4f\n', max(abs(x(2,:))));
fprintf('e1(t)稳态误差（t=25-30s）：%.6f\n', mean(abs(e(1, round(25/h):end))));
fprintf('e2(t)稳态误差（t=25-30s）：%.6f\n', mean(abs(e(2, round(25/h):end))));
fprintf('u(t)最大幅值：%.4f\n', max(abs(u)));
fprintf('\n=== 观测器行为验证 ===\n');



fprintf('总仿真时间完成！\n');