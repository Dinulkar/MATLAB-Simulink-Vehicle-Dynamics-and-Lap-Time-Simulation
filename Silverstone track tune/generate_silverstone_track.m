% Coordinate and width units: metres

% 1. File paths
trackFile = 'Silverstone.csv';

outputFile = 'Silverstone_Track_Data.mat';

if ~isfile(trackFile)
    error('Silverstone.csv not found: %s', trackFile);
end

% 2. Read original track data

rawData = readmatrix(trackFile, 'CommentStyle', '#');

if size(rawData,2) < 4
    error('Expected four columns: X, Y, right width, left width.');
end

rawData = rawData(:,1:4);
rawData = rawData(all(isfinite(rawData),2),:);

X_raw = rawData(:,1);
Y_raw = rawData(:,2);
w_right_raw = rawData(:,3);
w_left_raw = rawData(:,4);

% Remove duplicate consecutive points
keep = [true; hypot(diff(X_raw),diff(Y_raw)) > 1e-6];

X_raw = X_raw(keep);
Y_raw = Y_raw(keep);
w_right_raw = w_right_raw(keep);
w_left_raw = w_left_raw(keep);

%% 3. Calculate closed-loop distance

X_closed = [X_raw; X_raw(1)];
Y_closed = [Y_raw; Y_raw(1)];

segmentLength = hypot(diff(X_closed),diff(Y_closed));

s_raw = [0; cumsum(segmentLength)];

TrackLength = s_raw(end);

fprintf('Original point count: %d\n',length(X_raw));
fprintf('Track length: %.2f m\n',TrackLength);

%% 4. Resample the track

ds_track = 2.0;

s_track = (0:ds_track:TrackLength-ds_track)';

X_extended = [X_raw; X_raw(1)];
Y_extended = [Y_raw; Y_raw(1)];

w_right_extended = [w_right_raw; w_right_raw(1)];
w_left_extended = [w_left_raw; w_left_raw(1)];

X_track = interp1(s_raw,X_extended,s_track,'pchip');
Y_track = interp1(s_raw,Y_extended,s_track,'pchip');

w_tr_right = interp1(s_raw,w_right_extended,s_track,'pchip');
w_tr_left = interp1(s_raw,w_left_extended,s_track,'pchip');

%% 5. Calculate track heading

X_next = circshift(X_track,-1);
Y_next = circshift(Y_track,-1);

X_prev = circshift(X_track,1);
Y_prev = circshift(Y_track,1);

psi_track = atan2(Y_next-Y_prev,X_next-X_prev);

%% 6. Calculate signed curvature

dx1 = X_track-X_prev;
dy1 = Y_track-Y_prev;

dx2 = X_next-X_track;
dy2 = Y_next-Y_track;

A = hypot(dx1,dy1);
B = hypot(dx2,dy2);
C = hypot(X_next-X_prev,Y_next-Y_prev);

crossProduct = dx1.*dy2-dy1.*dx2;

denominator = A.*B.*C;

kappa_track = zeros(size(s_track));

valid = denominator > 1e-9;

kappa_track(valid) = ...
    2*crossProduct(valid)./denominator(valid);

%% 7. Calculate track boundaries

normalX = -sin(psi_track);
normalY =  cos(psi_track);

X_left = X_track + w_tr_left.*normalX;
Y_left = Y_track + w_tr_left.*normalY;

X_right = X_track - w_tr_right.*normalX;
Y_right = Y_track - w_tr_right.*normalY;

%% 8. Set initial vehicle position

X_initial = X_track(1);
Y_initial = Y_track(1);
psi_initial = psi_track(1);

%% 9. Basic geometry validation

fprintf('\n--- SILVERSTONE TRACK VALIDATION ---\n');

fprintf('Track length: %.2f m\n',TrackLength);
fprintf('Track points: %d\n',length(X_track));
fprintf('Resampling distance: %.2f m\n',ds_track);

fprintf('Maximum curvature: %.6f 1/m\n', ...
    max(abs(kappa_track)));

fprintf('Minimum right width: %.2f m\n', ...
    min(w_tr_right));

fprintf('Minimum left width: %.2f m\n', ...
    min(w_tr_left));

fprintf('Maximum right width: %.2f m\n', ...
    max(w_tr_right));

fprintf('Maximum left width: %.2f m\n', ...
    max(w_tr_left));

%% 10. Plot Silverstone circuit

figure('Name','Silverstone GP Track');

plot(X_left,Y_left,'k--','LineWidth',1);
hold on;

plot(X_right,Y_right,'k--','LineWidth',1);

plot(X_track,Y_track,'b','LineWidth',1.5);

plot(X_track(1),Y_track(1),'ro', ...
    'MarkerFaceColor','r');

axis equal;
grid on;

xlabel('X position (m)');
ylabel('Y position (m)');

title('Silverstone Grand Prix Circuit');

legend('Left boundary','Right boundary', ...
    'Centreline','Start position');

%% 11. Plot curvature

figure('Name','Silverstone Curvature');

plot(s_track,kappa_track,'LineWidth',1.2);

grid on;
xlabel('Distance along track (m)');
ylabel('Curvature (1/m)');
xlim([0,TrackLength]);
title('Silverstone Track Curvature');

%% 12. Save Simulink-compatible variables

save(outputFile, ...
    'X_track','Y_track','psi_track','kappa_track', ...
    's_track','TrackLength','ds_track', ...
    'w_tr_left','w_tr_right', ...
    'X_left','Y_left','X_right','Y_right', ...
    'X_initial','Y_initial','psi_initial');

fprintf('\nTrack data saved successfully:\n%s\n',outputFile);
