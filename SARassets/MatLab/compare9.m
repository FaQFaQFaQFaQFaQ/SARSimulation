% compare9.m
% Nine-angle MoM reference for the 9-plate SAR peak comparison.
% Uses the already computed 7-angle MoM in plate_angles.mat and runs the two
% missing angles (5, 10 deg) fresh with the Antenna Toolbox MoM.
clear; clc;

f = 9.6e9;
L = 0.2;
lambda = 299792458/f;
angles = [0 5 10 15 30 45 60 64.44 75];
csharp = [0 -19.3839 -19.8667 -21.6712 -26.4271 -31.9122 -32.4147 -31.1443 -32.0125];
old = load('plate_angles.mat');

n = numel(angles);
Smom = zeros(n,1);

for i = 1:n
    th = deg2rad(angles(i));
    j = find(abs(old.angles - angles(i)) < 1e-9, 1);
    if ~isempty(j)
        Smom(i) = old.Smom(j);
        fprintf('MoM %.2f deg: reused %.6f %+.6fi\n', angles(i), real(Smom(i)), imag(Smom(i)));
    else
        look = [sin(th); 0; cos(th)];
        S = pecPlatePolarimetry(f, L, L, look.', [0 1 0], lambda/10);
        Smom(i) = S(1,1);
        fprintf('MoM %.2f deg: fresh  %.6f %+.6fi\n', angles(i), real(Smom(i)), imag(Smom(i)));
    end
end

rcsMom = 10*log10(4*pi*abs(Smom).^2);
relMom = rcsMom - rcsMom(1);

fprintf('\n%6s %10s %10s\n','ang','MoM dBsm','MoM-0 dB');
for i = 1:n
    fprintf('%6.2f %10.3f %10.3f\n', angles(i), rcsMom(i), relMom(i));
end

fprintf('\n%6s %10s %10s %8s\n','ang','C#','MoM-0','C#-MoM');
for i = 1:n
    fprintf('%6.2f %10.2f %10.2f %8.2f\n', angles(i), csharp(i), relMom(i), csharp(i)-relMom(i));
end

save('plate_angles9.mat','angles','Smom','csharp');
