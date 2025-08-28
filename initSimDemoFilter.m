function filter = initSimDemoFilter(detection)
% Khởi tạo trackingUKF cho trạng thái [x; y; v; theta]
% Trong đó:
%   x, y   : vị trí
%   v      : tốc độ (không chia thành vx, vy)
%   theta  : hướng chuyển động

% Lấy vị trí và vận tốc từ đo lường
position = detection.Measurement(1:2);     % [x, y]
velocity = detection.Measurement(3:4);     % [vx, vy]
speed = norm(velocity);                    % tốc độ thực
theta = atan2(velocity(2), velocity(1));   % hướng từ vx, vy

% Trạng thái ban đầu [x; y; v; theta]
initialState = [position(1); position(2); speed; theta];

% Hàm chuyển trạng thái f(x, dt):
% Mô phỏng chuyển động đều theo hướng, và có thể thay đổi hướng nhẹ
f = @(x, dt)[
    x(1) + dt * x(3) * cos(x(4));   % x(t+1)
    x(2) + dt * x(3) * sin(x(4));   % y(t+1)
    x(3);                           % v giữ nguyên
    x(4) + dt * 0.1 * randn         % theta có thể đổi nhẹ
];

% Hàm đo lường h(x):
% Biến trạng thái [x; y; v; theta] → về dạng cảm biến đo được: [x; y; vx; vy]
h = @(x, varargin)[
    x(1);
    x(2);
    x(3) * cos(x(4));
    x(3) * sin(x(4))
];

% Khởi tạo bộ lọc UKF
filter = trackingUKF(...
    'StateTransitionFcn', f, ...
    'MeasurementFcn', h, ...
    'State', initialState, ...
    'StateCovariance', 10 * eye(4), ...
    'MeasurementNoise', 0.5 * eye(4), ...
    'ProcessNoise', diag([1 1 0.5 0.3]), ...
    'Alpha', 1e-2);
end