function [t, x, u] = get_run(out)
% Pull t, x, u out of a logged Simulink run, keeping only the
% part where balance control was on (after Lift Pendulum).

ds = out.logsout;
xs = ds.get('x').Values;
us = ds.get('u').Values;
es = ds.get('enable').Values;

t = xs.Time';
x = squeeze(xs.Data);
if size(x,1) ~= 4, x = x'; end                       % make it 4 x K

% Put u and enable on the same time points as x
u  = interp1(us.Time, double(squeeze(us.Data)), t, 'previous', 'extrap');
en = interp1(es.Time, double(squeeze(es.Data)), t, 'previous', 'extrap');

% Keep only from the moment balance control switched on
k0 = find(en > 0.5, 1);
if isempty(k0), error('Balance control never switched on - did you click Lift Pendulum?'); end
t = t(k0:end) - t(k0);          % restart time at 0
x = x(:, k0:end);
u = u(k0:end);
end