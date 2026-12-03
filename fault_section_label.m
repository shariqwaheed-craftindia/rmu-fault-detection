function [label, status] = fault_section_label(k, p)
%FAULT_SECTION_LABEL  Text for a detected section code.
%   [label, status] = fault_section_label(k)      (k = 0 means no fault)
%   label  : 'S3 (N2–N3)'               or '' for k = 0
%   status : 'Fault detected — S3 (N2–N3)'  or 'No fault detected'
%
%   Section numbering follows rmu_params: S1 starts at the 11 kV bus, Sk joins
%   N(k-1) and Nk for k = 1..6, and S7 (RMU only) joins N6 back to the bus.

if nargin < 2, p = rmu_params(); end
dash = char(8212);   % em dash
en   = char(8211);   % en dash
if isempty(k) || ~isfinite(k) || k <= 0
    label  = '';
    status = 'No fault detected';
    return;
end
k = round(k);
if k == 1
    ends = {'Bus', 'N1'};
elseif k <= p.N
    ends = {sprintf('N%d', k-1), sprintf('N%d', k)};
else
    ends = {sprintf('N%d', p.N), 'Bus'};
end
label  = sprintf('S%d (%s%s%s)', k, ends{1}, en, ends{2});
status = sprintf('Fault detected %s %s', dash, label);
end
