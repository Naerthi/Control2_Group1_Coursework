function uout = MPC_Pendulum(x, u_prev, t)
% Constrained MPC for the rotary pendulum: regulation to upright (x = 0), 
% LQR terminal cost, input-magnitude and input-rate limits.
%
% Inputs:
%   x       - current state [theta; alpha; theta_dot; alpha_dot] (rad, rad/s)
%   u_prev  - most recently applied input u(t-1) (V), used for the rate limit
%   t       - simulation time (s); t == 0 initialises the controller
% Output:
%   uout    - optimal control input u(t) = motor voltage vm (V)

persistent Controller  % Persistent optimizer object for re-use

if isempty(Controller) || t == 0
    %% --- 0) Prediction model (forward-Euler, from Forward_Euler.m) ---
    % --- System Initialization (executed only once) ---
    % A and B are calculated in forward euler and used in the MPC function
    A = evalin('base','Ad');   % 4x4,  A = I + ts*A_c
    B = evalin('base','Bd');   % 4x1,  B = ts*B_c
    nx = size(A,1);            % number of states (4)
    
    %% --- 1) MPC cost weights & horizon -------------------------------
    % Q weights the state deviation from upright [theta alpha theta_dot alpha_dot]
    % R weights the control effort (voltage)

    Q = [25 0 0 0;   % theta
         0 20 0 0;    % alpha  
         0 0 1 0;     % theta dot
         0 0 0 1];    % alpha dot
    R = 6;            % Penalise control effort



    N = 10;            % Prediction horizon
    
    % change Q and N values easily
    if evalin('base','exist(''MPC_Q'',''var'')')
        Q = evalin('base','MPC_Q');
    end
    if evalin('base','exist(''MPC_R'',''var'')')
        R = evalin('base','MPC_R');
    end
    if evalin('base','exist(''MPC_N'',''var'')')
        N = evalin('base','MPC_N');
    end
    
    %% --- 2) Constraints --------------------------------
    % Input constraints: magnitude and rate

    u_max = 10;               % V, below the 10 V saturation
    du_max = 2;            % V per 2 ms step (= 50 V/s)
    use_terminal = true;     % turn off when no need terminal cost

    if evalin('base','exist(''MPC_umax'',''var'')')
        u_max  = evalin('base','MPC_umax');  
    end

    if evalin('base','exist(''MPC_dumax'',''var'')')
        du_max = evalin('base','MPC_dumax'); 
    end
    
    if evalin('base','exist(''MPC_useP'',''var'')')
        use_terminal = evalin('base','MPC_useP'); 
    end

                      
    %% --- 3) Terminal cost from LQR (stability) -----------------------
    % P solves the discrete Riccati equation for (A,B,Q,R).
    if use_terminal
        [~, P] = dlqr(A, B, Q, R);   % 4x4 terminal weight
    else
        P = zeros(nx);               % terminal cost switched off
    end

    %% --- 4) Build the YALMIP problem --------------------------------
    yalmip('clear')  % avoid variable accumulation across rebuilds

    % Decision variables over the horizon
    u = sdpvar(repmat(1,1,N),   repmat(1,1,N));    % u{1}..u{N}
    xp = sdpvar(repmat(nx,1,N+1), repmat(1,1,N+1));  % predicted states xp{1}..xp{N+1}



    % Parameter (set at every call, not optimised)
    u_prev_p = sdpvar(1,1);   % last applied input u(t-1)



    % Build cost and constraints
    constraints = [];
    objective = 0;


    %% --- 5) Stage cost, dynamics, and constraints --------------------
    for k = 1:N
        % Stage cost: regulate to upright (x = 0, u = 0)
        objective = objective + xp{k}'*Q*xp{k} + u{k}'*R*u{k};
        % System dynamics (prediction model)
        constraints = [constraints, xp{k+1} == A*xp{k} + B*u{k}];
        % Input-magnitude limit
        constraints = [constraints, -u_max <= u{k} <= u_max];

        % Input-rate limit: du(t) = u(t) - u(t-1)
        if k == 1
            % first move is limited relative to the last applied input
            constraints = [constraints, -du_max <= u{1} - u_prev_p <= du_max];
        else
            % later moves are limited relative to the previous planned input
            constraints = [constraints, -du_max <= u{k} - u{k-1} <= du_max];
        end
    end
 

   %% --- 6) Terminal cost on terminal state error --------------------
    % x_{N+1}' P x_{N+1}: approximates the LQR cost beyond the horizon.
     objective = objective + xp{N+1}'*P*xp{N+1};

    % Solver settings
    ops = sdpsettings('solver','quadprog','verbose',0);

    % inputs = {measured state, last applied input}, output = first input u(t).
    Controller = optimizer(constraints, objective, ops, {xp{1}, u_prev_p}, u{1});
end
% Solve at every call
[uout, problem] = Controller({x, u_prev});
if problem
    % Solver failed: hold the last applied input
    % (satisfies the rate limit, unlike jumping to 0)
    uout = u_prev;
end
end