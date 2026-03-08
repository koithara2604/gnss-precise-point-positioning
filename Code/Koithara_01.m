%% Advanced Concepts for Positioning and Navigation
%% Exercise 1: Precise Point Positioning
%% Leeya Don Koithara (10048468)

clc;
clear;
format long;

load ACPN_PPP_data.mat %loading the provided data

a = 480; % Number of epochs in 4 hours duration
b = 32;  % Number of satellites
m = 468; % 1st epoch based on the last 3 digit of matriculation number
n = m + a-1; % last epoch, when considering 4 hours duration

%% Task 1a : Satellite Visibility and its DOP values

% Satellite Visibility
data_used  = OMC.CODE(m:n,:); % data subset for the required epoch 
sat = visible_sat(a,b,m,n,data_used); 

% Dilution of Precision (DOP) values for the visible satellite
azimuth = SATPOS.AZI(m:n,:); % azimuth of the satellites for the required epoch 
elevation = SATPOS.ELEV(m:n,:); % elevation of the satellites for the required epoch 
DOP_values(a,b,azimuth, elevation);

%% Task 1b : Design matrix and the Stochastic model with an elevation-dependent weighting scheme according to ~1/sin2(E).

% Receiver reference co-ordinates
A.X = 3800689.4257;
A.Y = 882077.6724;
A.Z = 5028791.5720;

% Satellites co-ordiantes
K.X = SATPOS.X(m:n,:);
K.Y = SATPOS.Y(m:n,:);
K.Z = SATPOS.Z(m:n,:);

% Observed Value
OMC_C = OMC.CODE(m:n,:);
OMC_P = OMC.PHAS(m:n,:);

% Zenith Wet Delay (matrix with mapping function values)
ZWD = MFW(m:n,:);

% Removing satellites with no data
data_used(:,all(isnan(data_used))) = [];
K.X(:,all(isnan(K.X))) = [];
K.Y(:,all(isnan(K.Y))) = [];
K.Z(:,all(isnan(K.Z))) = [];
OMC_C(:,all(isnan(OMC_C))) = [];
OMC_P(:,all(isnan(OMC_P))) = [];
ZWD(:,all(isnan(ZWD))) = [];
azimuth(:,all(isnan(azimuth))) = [];
elevation(:,all(isnan(elevation))) = [];
E_dist = sqrt(((K.X-A.X).^2)+((K.Y-A.Y).^2)+((K.Z-A.Z).^2)); % Eucledian distance between Satellite and Receiver

% Unit vector from Satellite to receiver, same for both code and phase observation
S.XK = -(K.X-A.X)./E_dist;
S.YK = -(K.Y-A.Y)./E_dist;
S.ZK = -(K.Z-A.Z)./E_dist;

% Design Matrix PPP
A_matrix = design_matrix(a,b,m,n,E_dist,S,data_used,sat,azimuth, elevation,OMC_C,OMC_P,ZWD,A)

% Stochastic Model
variance = 1; % given 
Q_ll = inv(A_matrix.P);
Sigma_ll = variance^2 * Q_ll; % Variance Co-variance Matrix
[p q] =size(Sigma_ll);
disp("Stochastic Model: [ " + p + " X " + q + " ]");
disp(" ");

%% Task 1c : Solution using the one-step/batch least-squares approach
LSA = Least_Square_Adjustment(a,b,A_matrix,A,sat,OMC_C,OMC_P,ZWD);
% Display Static and Kinematic components
disp("Static components based on Least Square Adjustment:");
disp(LSA.static);
disp("Kinematic components based on Least Square Adjustment:");
disp(LSA.kinematic);

%% Task 1d : Solution using the pre-elimination/back-substitution least-squares approach
pe_bs = back_substitution_LSA(a, b,A_matrix, sat,A);
% Display Static and Kinematic components
disp("Static components based on pre-elimination/back-substitution Least Square Adjustment:");
disp(pe_bs.static);
disp("Kinematic components based on pre-elimination/back-substitution Least Square Adjustment:");
disp(pe_bs.kinematic);

%% Task 2a : Static and kinematic horizontal components (North, East) as a 2D scatter plot.
topo_centric = horizontal_components(A,LSA);

%% Task 2b :kinematic coordinate components (North, East, Up) as a function of time, RMSE, the standard deviation
time = 1:a;
sigma_k = coordinate_components(topo_centric,time);

%% Task 2c : Formal standard deviations of the static and kinematic topocentric coordinates
formal_SD(a,b,sigma_k,time,LSA,topo_centric,sat);

%% Task 3 : Plot the other estimated parameters
ambiguity(LSA,time);

%% Task 4 : Plot the code and carrier phase residuals as a function of satellite elevation angle
residual_elevation(elevation, LSA);
