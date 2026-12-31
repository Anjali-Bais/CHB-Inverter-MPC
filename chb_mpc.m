function [g, vlev, nchg] = chb_mpc(i_meas, t, Ipk, f, Vdc, R, L, Ts, lambda)
%#codegen
% FCS-MPC for a single-phase Cascaded H-Bridge inverter (RL load)
% Cost function (as in the project document):
%   J = |iref(k+2) - ipred(k+2)| + lambda * (number of bridges that change state)
% All 3^nb bridge-state combinations are evaluated every sample.
%
% Use: paste into a MATLAB Function block, set the block sample time to Ts,
% and put a Unit Delay (sample time Ts) on output g to emulate the
% one-sample computation delay that the delay compensation assumes.
%
% Inputs : i_meas  measured load current at instant k     [A]
%          t       simulation time (Clock block)           [s]
%          Ipk, f  reference current peak [A], frequency [Hz]
%          Vdc     dc voltage per bridge (= Vtot/nb)       [V]
%          R, L    load resistance [ohm], inductance [H]
%          Ts      controller sample time                  [s]
%          lambda  switching penalty [A per bridge change]
%                  must be below Ts*Vdc/L or the controller stalls
% Outputs: g       1 x 4nb gate signals, [S1 S2 S3 S4] per bridge
%          vlev    inverter output voltage chosen          [V]
%          nchg    bridges that changed state this sample (sum it and
%                  divide by time and nb to get changes/s per bridge)
%
% Project values: Vdc = 100, R = 10, L = 0.02, Ts = 20e-6, Ipk = 8,
%                 f = 50, lambda = 0.02 (5-level)
% For 7 or 9 levels set nb = 3 or 4, Vdc = 200/nb, and rescale lambda
% to about 0.2*Ts*Vdc/L (0.013 for 7-level, 0.01 for 9-level).

nb = 2;                         % number of H-bridges -> 2*nb+1 levels
ns = 3^nb;                      % number of switching-state combinations

persistent S cell_st
if isempty(S)
    % Table of all bridge-state combinations, each entry -1, 0 or +1
    S = zeros(ns, nb);
    for j = 1:ns
        r = j - 1;
        for c = 1:nb
            S(j, c) = mod(r, 3) - 1;
            r = floor(r/3);
        end
    end
    cell_st = zeros(1, nb);     % all bridges start at 0 V
end

% Discrete model: i(k+1) = a*i(k) + b*v(k)
a = 1 - R*Ts/L;
b = Ts/L;

% 1) Delay compensation: predict i(k+1) with the state already applied
i_k1 = a*i_meas + b*sum(cell_st)*Vdc;

% 2) Reference two steps ahead
i_ref = Ipk*sin(2*pi*f*(t + 2*Ts));

% 3) Evaluate every combination and keep the lowest cost
J_best = inf;
j_opt  = 1;
nchg   = 0;
for j = 1:ns
    i_k2    = a*i_k1 + b*sum(S(j, :))*Vdc;
    changes = sum(S(j, :) ~= cell_st);
    J = abs(i_ref - i_k2) + lambda*changes;
    if J < J_best
        J_best = J;
        j_opt  = j;
        nchg   = changes;
    end
end

cell_st = S(j_opt, :);
vlev    = sum(cell_st)*Vdc;

% 4) Gate signals. Leg A = S1 (upper), S2 (lower); leg B = S3, S4.
%    +1: S1,S4 on   -1: S2,S3 on   0: S2,S4 on (both lower switches)
%    Check this order against the gate input order of your bridge block.
g = zeros(1, 4*nb);
for c = 1:nb
    idx = 4*c-3 : 4*c;
    if cell_st(c) == 1
        g(idx) = [1 0 0 1];
    elseif cell_st(c) == -1
        g(idx) = [0 1 1 0];
    else
        g(idx) = [0 1 0 1];
    end
end
end
