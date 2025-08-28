% --- MAIN.M: KẾT HỢP PURE PURSUIT VÀ NLMPC ---
% Khởi tạo kịch bản
scenario = drivingScenario;
scenario.SampleTime = 0.1;
rng(1);

% Khởi tạo đường và xe
roadCenters = [-0.3 30.1 0;
    46.3 30.1 0;
    52.8 19.2 0;
    39.5 14.5 0;
    51.5 1.5 0;
    48.4 -9.2 0;
    59.1 -12.6 0;
    59.3 -27.7 0;
    50.7 -35.8 0;
    58 -52.4 0;
    46.6 -55.5 0;
    39.8 -67.5 0;
    -0.6 -66.5 0;
    -51.9 -66 0;
    -46.7 -16.2 0;
    -53.2 30.4 0;
    -0.3 30.1 0];
road(scenario, roadCenters, 'Name', 'Road');
car = vehicle(scenario, 'ClassID', 2, 'Position', [-0.2 30.1 0], ...
    'Mesh', driving.scenario.carMesh, 'Name', 'BlueCar');

% Tạo quỹ đạo cho xe car
waypoints = [-0.2 30.1 0;
    11 30.2 0;
    21.5 31 0;
    38.3 31.9 0;
    48.6 28.2 0;
    53.4 25.9 0;
    54 19.9 0;
    49.4 16.8 0;
    43.4 16.2 0;
    39.2 13.7 0;
    40.9 8.8 0;
    48 6.3 0;
    52.3 1.7 0;
    50 -4.5 0;
    48 -9.7 0;
    55.7 -12.2 0;
    61.1 -14.2 0;
    63.9 -21.1 0;
    60.5 -27.9 0;
    53.7 -32.4 0;
    49.7 -38.4 0;
    54.5 -44.4 0;
    59.4 -49 0;
    56.2 -53.2 0;
    48.6 -56.4 0;
    42.9 -58.6 0;
    39.4 -66.6 0;
    35.7 -71.2 0;
    22.4 -72.9 0;
    7.8 -69.7 0;
    -4.4 -66.3 0;
    -30.6 -71.7 0;
    -49.1 -69.2 0;
    -55.6 -58.6 0;
    -53.9 -39.9 0;
    -46 -15.6 0;
    -53.9 7.7 0;
    -57.1 21.9 0;
    -49.4 34.2 0;
    -34 39.6 0;
    -10.9 32.5 0;
    1.6 30.8 0];
numLaps = 2;
waypoints2 = repmat(waypoints(1:end-1,:), numLaps, 1);
waypoints2(end+1,:) = waypoints(end,:);
trajectory(car, waypoints2, 2.3);  % Vận tốc 1m/s

% Khởi tạo xe ego
egoCar = vehicle(scenario, 'ClassID', 1, 'Position', [-2.2 -2.6 0], ...
    'Mesh', driving.scenario.carMesh, 'Name', 'Car1');

% Khởi tạo cảm biến
sensor_offset = [0.75*egoCar.Wheelbase, 0];
sensors = { visionDetectionGenerator('SensorIndex', 7, 'FalsePositivesPerImage', 0, ...
    'DetectionProbability', 1.0, 'SensorLocation', sensor_offset, ...
    'Height', 2.5, 'MaxRange', 80, 'DetectorOutput', 'Objects only') };
sensors{1}.ActorProfiles = actorProfiles(scenario);

% Khởi tạo tracker
tracker = multiObjectTracker('FilterInitializationFcn', @initSimDemoFilter, ...
    'AssignmentThreshold', 15, ...
    'ConfirmationThreshold', [2 3], ...
    'DeletionThreshold', 2);

% Hiển thị
positionSelector = [1 0 0 0; 0 0 1 0];
velocitySelector = [0 1 0 0; 0 0 0 1];
BEP = createDemoDisplay(egoCar, sensors);

%% Khởi tạo NLMPC
nlobj = nlmpc(4, 4, 2);  % 4 states, 4 outputs, 2 inputs
nlobj.Ts = 0.1;
nlobj.PredictionHorizon = 10;
nlobj.ControlHorizon = 2;

% Đặt mô hình phi tuyến cho NLMPC
nlobj.Model.StateFcn = @(x,u) vehicleKinematics(x,u,nlobj.Ts);
nlobj.Model.OutputFcn = @(x,u) x;  % Đầu ra là toàn bộ trạng thái
nlobj.Model.IsContinuousTime = false;

% Ràng buộc
nlobj.MV(1).Min = -6; nlobj.MV(1).Max = 10;       % Gia tốc
nlobj.MV(2).Min = -0.5; nlobj.MV(2).Max = 0.5;    % Góc lái

nlobj.States(1).Min = -100; nlobj.States(1).Max = 100;  % X
nlobj.States(2).Min = -100; nlobj.States(2).Max = 100;  % Y
nlobj.States(3).Min = -pi; nlobj.States(3).Max = pi;    % Yaw
nlobj.States(4).Min = 0; nlobj.States(4).Max = 30;      % Speed - tăng lên 30 để phù hợp với tốc độ bứt tốc

% Trọng số - tập trung nhiều vào tốc độ và làm mịn đầu ra
nlobj.Weights.OutputVariables = [0.8 0.8 1.0 2.0];  % [x, y, yaw, speed]
nlobj.Weights.ManipulatedVariables = [0.2 0.2];
nlobj.Weights.ManipulatedVariablesRate = [0.1 0.3]; % Tăng làm mịn cho góc lái

% Xác thực mô hình NLMPC
validateFcns(nlobj, [0;0;0;0], [0;0]);

% Khởi tạo trạng thái và đầu vào
x_mpc = [egoCar.Position(1:2), deg2rad(egoCar.Yaw), 0]';
u0 = [0; 0];
lastMV = u0;  % Lưu giá trị điều khiển cuối

% Tạo options cho NLMPC
options = nlmpcmoveopt();
options.Parameters = struct();

%% Khởi tạo biến theo dõi giai đoạn điều khiển (thay thế persistent)
if ~isappdata(0, 'controlStage')
    setappdata(0, 'controlStage', 'intercept'); % Khởi tạo giai đoạn đánh chặn
end

%% Vòng lặp mô phỏng
while advance(scenario) && ishghandle(BEP.Parent)
    x = x_mpc;
    time = scenario.SimulationTime;
    detectionClusters = {};
    dCount = 0;
    
    %% Thu thập dữ liệu cảm biến và cập nhật tracker
    for i = 1:numel(sensors)
        [sensorDets, numValid, ~] = sensors{i}(targetPoses(egoCar), time);
        if numValid > 0 && ~isempty(sensorDets)
            for j = 1:numValid
                sensorDets{j}.Measurement = sensorDets{j}.Measurement([1 2 4 5]);
                sensorDets{j}.MeasurementNoise = sensorDets{j}.MeasurementNoise([1 2 4 5], [1 2 4 5]);
                dCount = dCount + 1;
                detectionClusters{dCount,1} = sensorDets{j};
            end
        end
    end
    
    confirmedTracksAll = updateTracks(tracker, detectionClusters, time);
    confirmedTracks = confirmedTracksAll([confirmedTracksAll.Age] >= 1);
    
    %% Tính khoảng cách camera-đuôi xe car
    yaw_ego = x(3);
    R_ego = [cos(yaw_ego) -sin(yaw_ego); sin(yaw_ego) cos(yaw_ego)];
    camPos = x(1:2) + R_ego * sensor_offset';
    
    yaw_car = deg2rad(car.Yaw);
    car_length = car.Length;
    rear_offset = -car_length/2;
    rearPos = car.Position(1:2)' + [cos(yaw_car); sin(yaw_car)] * rear_offset;
    
    cam_to_rear = norm(camPos - rearPos);
    fprintf('[DEBUG] time=%.2f, cam_to_rear=%.2f (camera-đuôi car)\n', time, cam_to_rear);
    
    %% Xử lý điều khiển
    if ~isempty(confirmedTracks)
        % Lấy thông tin từ track đầu tiên
        selectedTrack = confirmedTracks(1);
        carTrackPos = selectedTrack.State(1:2);
        carTrackV = selectedTrack.State(3);
        carTrackYaw = selectedTrack.State(4);
        
        % Dự đoán vị trí tương lai của xe car - tăng thời gian dự đoán
        T_pred = 2.0;  % Thời gian dự đoán tối ưu theo UKF
        carPos_est = carTrackPos + T_pred * carTrackV * [cos(carTrackYaw); sin(carTrackYaw)];
        
        % Xác định điểm đánh chặn - tăng khoảng cách đánh chặn
        d_front = 12;  % Khoảng cách đánh chặn
        interceptPoint = carPos_est + d_front * [cos(carTrackYaw); sin(carTrackYaw)];
        
        vecCarToEgo = x(1:2) - carPos_est;
        if dot(vecCarToEgo, [cos(carTrackYaw); sin(carTrackYaw)]) > 0
            interceptPoint = x(1:2) + 15 * [cos(carTrackYaw); sin(carTrackYaw)];
        end
        
        % --- THÊM MỚI: TẠO ĐIỂM MỚI XA HƠN KHI ĐÃ GẦN ĐIỂM ĐÁNH CHẶN ---
        if cam_to_rear < 15  
            % Tính toán một điểm xa hơn để xe tiếp tục di chuyển
            forwardPoint = carPos_est + (d_front + 40) * [cos(carTrackYaw); sin(carTrackYaw)];
            
            % Sử dụng điểm này thay thế cho điểm đánh chặn khi đã gần
            if norm(x(1:2) - interceptPoint) < 10
                interceptPoint = forwardPoint;
                fprintf('[INFO] Đã gần đến điểm đánh chặn, tạo điểm mới xa hơn để tiếp tục di chuyển\n');
            end
        end
        
        %% TÍNH TOÁN PURE PURSUIT LUÔN LUÔN THỰC HIỆN
        % Tính góc lái bằng Pure Pursuit - luôn thực hiện để có sẵn góc đánh chặn
        L = 2.5;
        dx = interceptPoint(1) - x(1);
        dy = interceptPoint(2) - x(2);
        alpha = atan2(dy, dx) - x(3);
        lookaheadDist = norm(interceptPoint - x(1:2));
        delta_PP = atan2(2 * L * sin(alpha) / (lookaheadDist + 1e-6), 1);
        maxSteering = 0.4;
        delta_PP = max(min(delta_PP, maxSteering), -maxSteering);
        
        % Xác định tốc độ mong muốn - tăng ngưỡng bứt tốc
        if cam_to_rear <= 15  % Ngưỡng kích hoạt bứt tốc
            desiredSpeed = 30;
            fprintf('[DEBUG] >>>>> BỨT TỐC ĐỂ CHẶN ĐẦU! <<<<<\n');
        else
            desiredSpeed = min(15, x(4) + 3);
        end
        
        % Tính toán gia tốc với điều khiển tỷ lệ đơn giản
        a_PP = (desiredSpeed - x(4)) / nlobj.Ts;
        
        %% THỬ CHẠY NMPC CHO CHUYỂN ĐỘNG ỔN ĐỊNH
        enableNMPC = true;  % Mặc định cho phép NMPC
        
        % Tạo tham chiếu cho NMPC
        x_ref = zeros(nlobj.PredictionHorizon+1, 4);
        for i = 1:nlobj.PredictionHorizon+1
            % Nội suy tuyến tính từ hiện tại đến điểm đích
            alpha = min(1.0, (i-1)/nlobj.PredictionHorizon);
            
            % Nội suy vị trí
            x_ref(i,1) = x(1) + alpha * (interceptPoint(1) - x(1));
            x_ref(i,2) = x(2) + alpha * (interceptPoint(2) - x(2));
            
            % Nội suy hướng
            target_yaw = atan2(interceptPoint(2)-x(2), interceptPoint(1)-x(1));
            ang_diff = wrapToPi(target_yaw - x(3));
            x_ref(i,3) = wrapToPi(x(3) + alpha * ang_diff);
            
            % Nội suy tốc độ - luôn đảm bảo tốc độ cao khi cần bứt tốc
            if cam_to_rear <= 12
                x_ref(i,4) = desiredSpeed; % Luôn đặt tốc độ mục tiêu là 30 khi cần bứt tốc
            else
                x_ref(i,4) = x(4) + alpha * (desiredSpeed - x(4));
            end
        end
        
        % Thử chạy NMPC
        a_MPC = a_PP;   % Mặc định nếu NMPC thất bại
        delta_MPC = delta_PP; % Mặc định nếu NMPC thất bại
        
        try
            [mv, ~, info] = nlmpcmove(nlobj, x, lastMV, x_ref, [], options);
            lastMV = mv;
            a_MPC = mv(1);
            delta_MPC = mv(2);
            fprintf('[DEBUG] NMPC OK: a=%.2f, delta=%.2f\n', a_MPC, delta_MPC);
        catch ME
            warning('Controller:NLMPCError', 'NMPC gặp lỗi. Chỉ dùng Pure Pursuit.');
            enableNMPC = false;
        end
        
        %% PHỐI HỢP ĐẦU RA ĐIỀU KHIỂN
        % Khoảng cách an toàn để chuyển từ đánh chặn sang ổn định - giảm xuống
        safe_distance = 5; % Giảm từ 15m xuống 5m để đánh chặn lâu hơn
        
        % Đọc trạng thái hiện tại
        controlStage = getappdata(0, 'controlStage');
        
        % Logic chuyển đổi giai đoạn - sửa lại để ưu tiên đánh chặn
        if strcmp(controlStage, 'intercept') && cam_to_rear < safe_distance
            setappdata(0, 'controlStage', 'stabilize');
            fprintf('[DEBUG] Chuyển sang giai đoạn ỔN ĐỊNH\n');
        elseif strcmp(controlStage, 'stabilize') && cam_to_rear > safe_distance + 7
            setappdata(0, 'controlStage', 'intercept');
            fprintf('[DEBUG] Chuyển sang giai đoạn ĐÁNH CHẶN\n');
        end
        
        % Cập nhật trạng thái hiện tại
        controlStage = getappdata(0, 'controlStage');
        
        % Quyết định đầu ra điều khiển dựa vào giai đoạn
        if strcmp(controlStage, 'intercept')
            % Giai đoạn đánh chặn: ưu tiên góc lái Pure Pursuit và tốc độ cao
            a = a_PP;
            delta = delta_PP;
            fprintf('[DEBUG] MODE: ĐÁNH CHẶN - Dùng góc lái Pure Pursuit\n');
        else
            % Giai đoạn ổn định: kết hợp điều khiển nhưng vẫn ưu tiên tốc độ cao khi cần
            if enableNMPC
                % Góc lái: kết hợp cả hai với tỷ lệ phù hợp (Pure Pursuit cho phản ứng nhanh)
                blendFactor = max(0, min(1, cam_to_rear / safe_distance - 0.5)); % 0.5 -> 1.0 khi khoảng cách tăng
                delta = (1-blendFactor) * delta_PP + blendFactor * delta_MPC;
                
                % Gia tốc: ưu tiên Pure Pursuit khi cần bứt tốc, NMPC khi không cần
                if cam_to_rear <= 12
                    a = a_PP;  % Luôn dùng gia tốc Pure Pursuit khi cần bứt tốc
                else
                    a = a_MPC;  % Dùng NMPC để mượt mà khi không cần bứt tốc
                end
                
                fprintf('[DEBUG] MODE: ỔN ĐỊNH - Kết hợp (%.1f%% PP, %.1f%% MPC)\n', ...
                       (1-blendFactor)*100, blendFactor*100);
            else
                % Nếu NMPC thất bại, quay về Pure Pursuit
                a = a_PP;
                delta = delta_PP;
                fprintf('[DEBUG] MODE: ỔN ĐỊNH - Dùng Pure Pursuit (NMPC thất bại)\n');
            end
        end
        
        % --- THÊM MỚI: ĐẢM BẢO XE LUÔN TIẾP TỤC DI CHUYỂN Ở KHOẢNG CÁCH CUỐI ---
        if cam_to_rear < 15 && x(4) < 15
            a = max(a, 3);  % Đảm bảo luôn tăng tốc mạnh trong khoảng 15m cuối nếu tốc độ < 15m/s
            fprintf('[INFO] >>>>> ĐẢM BẢO TIẾP TỤC DI CHUYỂN MẠNH! <<<<<\n');
        end
        
        % Luôn đảm bảo có tốc độ tối thiểu
        if x(4) < 5
            a = max(a, 2);  % Không bao giờ để xe chậm hơn 5m/s
        end
        
        u = [a; delta];
        
    else
        % Không có track nào, giảm tốc
        u = [-(x(4))/nlobj.Ts; 0];
        lastMV = u;
    end
    
    %% Cập nhật trạng thái xe
    x_mpc = vehicleKinematics(x, u, nlobj.Ts);
    egoCar.Position = [x_mpc(1), x_mpc(2), 0];
    egoCar.Yaw = rad2deg(x_mpc(3));
    egoCar.Velocity = [cos(x_mpc(3)), sin(x_mpc(3)), 0] * x_mpc(4);
    
    % Cập nhật hiển thị
    updateBEP(BEP, egoCar, detectionClusters, confirmedTracks, positionSelector, velocitySelector);
end