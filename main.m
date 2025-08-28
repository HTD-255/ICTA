% main.m - Ego actively intercepts and overtakes car, always tries to move ahead of the car, not behind.
% (Logic: Ego always targets a point in front of the car by a fixed distance, with prediction to compensate for tracker delay.
% When within a close distance, ego will ignore the car and drive straight ahead to overtake.)

scenario = drivingScenario;
scenario.SampleTime = 0.1;
rng(1);

roadCenters = [40.4 2.2 0; -2.9 8 0; -41.3 3.7 0; -40.8 -65.9 0; -1 -70.3 0; 43.3 -64.5 0; 40.4 2.2 0];
road(scenario, roadCenters, 'Name', 'Road');
car = vehicle(scenario, 'ClassID', 2, 'Position', [42.2 10.3 0], 'Mesh', driving.scenario.carMesh, 'Name', 'BlueCar');

waypoints = [-18.5 7.6 0; 7.8 7.6 0; 25.8 7.1 0; 43.3 0.7 0; 56.5 -11.9 0; 63.7 -30.4 0; 58.4 -52.3 0; 46.7 -63 0;
              25.8 -71.3 0; 6.8 -70.8 0; -11.7 -71.3 0; -26.7 -69.8 0; -43.3 -64.9 0; -57.4 -53.7 0; -63.7 -32.8 0;
              -59.3 -10.9 0; -45.7 1.7 0; -30.1 7.1 0; -18.5 8 0];
numLaps = 2;
waypoints2 = repmat(waypoints(1:end-1,:), numLaps, 1);
waypoints2(end+1,:) = waypoints(end,:);
trajectory(car, waypoints2, 0.5);

egoCar = vehicle(scenario, 'ClassID', 1, 'Position', [-16.7 -30.4 0], 'Mesh', driving.scenario.carMesh, 'Name', 'Car1');

sensors = { visionDetectionGenerator('SensorIndex', 7, 'FalsePositivesPerImage', 0, 'DetectionProbability', 1.0, ...
    'SensorLocation', [0.75*egoCar.Wheelbase 0], 'Height', 2.5, 'MaxRange', 80, 'DetectorOutput', 'Objects only') };
sensors{1}.ActorProfiles = actorProfiles(scenario);

tracker = multiObjectTracker('FilterInitializationFcn', @initSimDemoFilter, ...
    'AssignmentThreshold', 15, ...
    'ConfirmationThreshold', [2 3], ...
    'DeletionThreshold', 2);

positionSelector = [1 0 0 0; 0 0 1 0];
velocitySelector = [0 1 0 0; 0 0 0 1];
BEP = createDemoDisplay(egoCar, sensors);

nlobj = nlmpc(4, 4, 2);
nlobj.Ts = 0.1;
nlobj.PredictionHorizon = 10;
nlobj.ControlHorizon = 2;
nlobj.Model.StateFcn = @(x,u) vehicleKinematics(x,u,nlobj.Ts);
nlobj.Model.IsContinuousTime = false;
nlobj.MV(1).Min = -6; nlobj.MV(1).Max = 10;
nlobj.MV(2).Min = -0.5; nlobj.MV(2).Max = 0.5;
nlobj.States(1).Min = -100; nlobj.States(1).Max = 100;
nlobj.States(2).Min = -100; nlobj.States(2).Max = 100;
nlobj.States(3).Min = -pi; nlobj.States(3).Max = pi;
nlobj.States(4).Min = 0; nlobj.States(4).Max = 25;
nlobj.Weights.OutputVariables = [1 1 0 0];
nlobj.Weights.ManipulatedVariables = [0.2 0.2];
nlobj.Weights.ManipulatedVariablesRate = [0.1 0.1];

x_mpc = [egoCar.Position(1:2), deg2rad(egoCar.Yaw), 0]';
u0 = [0; 0];

fovAngle = deg2rad(60); % camera 60 degree

while advance(scenario) && ishghandle(BEP.Parent)
    x = x_mpc;
    time = scenario.SimulationTime;
    detectionClusters = {};
    dCount = 0;
    numValidDets = 0;
    for i = 1:numel(sensors)
        [sensorDets, numValid, ~] = sensors{i}(targetPoses(egoCar), time);
        numValidDets = numValidDets + numValid;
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

    % --- Chọn track gần nhất với car thật ---
    minDist = inf;
    selectedTrack = [];
    for i = 1:numel(confirmedTracks)
        trackPos = confirmedTracks(i).State(1:2);
        dist = norm(trackPos - car.Position(1:2));
        if dist < minDist
            minDist = dist;
            selectedTrack = confirmedTracks(i);
        end
    end

    if ~isempty(selectedTrack)
        % --- Dự đoán vị trí hiện tại xe car từ track (bù trễ tracker) ---
        carTrackPos = selectedTrack.State(1:2);
        carTrackV   = selectedTrack.State(3);
        carTrackYaw = selectedTrack.State(4);
        T_pred = 0.8; % Thời gian dự đoán bù trễ (điều chỉnh nếu cần)
        carPos_est = carTrackPos + T_pred * carTrackV * [cos(carTrackYaw); sin(carTrackYaw)];

        egoPos = x(1:2);
        dist2car = norm(egoPos - carPos_est);

        d_front = 8; % mét phía trước đầu xe car
        interceptPoint = carPos_est + d_front * [cos(carTrackYaw); sin(carTrackYaw)];

        % Nếu ego đã vượt lên trước xe car, tiếp tục tiến thẳng
        vecCarToEgo = egoPos - carPos_est;
        if dot(vecCarToEgo, [cos(carTrackYaw); sin(carTrackYaw)]) > 0
            interceptPoint = egoPos + 15 * [cos(carTrackYaw); sin(carTrackYaw)];
        end

        % === PHI THẲNG VƯỢT LÊN NẾU ĐỦ GẦN ===
        closeDist = 30; % ngưỡng khoảng cách để vượt luôn
        if dist2car < closeDist
            interceptPoint = egoPos + 18 * [cos(x(3)); sin(x(3))]; % phi thẳng theo hướng hiện tại
        end

        desiredSpeed = min(15, x(4) + 3);

        % Điều khiển tới interceptPoint
        L = 2.5;
        dx = interceptPoint(1) - x(1);
        dy = interceptPoint(2) - x(2);
        alpha = atan2(dy, dx) - x(3);
        lookaheadDist = norm(interceptPoint - x(1:2));
        delta = atan2(2 * L * sin(alpha) / (lookaheadDist + 1e-6), 1);
        maxSteering = 0.4;
        delta = max(min(delta, maxSteering), -maxSteering);

        a = (desiredSpeed - x(4)) / nlobj.Ts;
        u = [a; delta];
    else
        u = [-(x(4))/nlobj.Ts; 0];
    end

    x_mpc = vehicleKinematics(x, u, nlobj.Ts);
    egoCar.Position = [x_mpc(1), x_mpc(2), 0];
    egoCar.Yaw = rad2deg(x_mpc(3));
    egoCar.Velocity = [cos(x_mpc(3)), sin(x_mpc(3)), 0] * x_mpc(4);

    updateBEP(BEP, egoCar, detectionClusters, confirmedTracks, positionSelector, velocitySelector);
end