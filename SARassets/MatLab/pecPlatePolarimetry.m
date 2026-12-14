function [S,residual] = pecPlatePolarimetry(frequency,lengthX,widthY,look,alongTrack,maxEdge,cornerAngle)
%PECPLATEPOLARIMETRY 单块真空 PEC 薄板的单站复散射振幅（米）。需要 Antenna Toolbox。
% 板中心为原点，长边沿局部 X，宽边沿局部 Y。look 是雷达指向板的传播方向，
% alongTrack 是雷达航向，两者都用板的局部正交坐标表示。
% S 的行为接收 H,V，列为发射 H,V。与 Unity 的名称对应为 [HH,VH; HV,VV]。
% 入射场在原点的幅度为 1 V/m；单通道 RCS 为 4*pi*abs(S).^2。
% 可选 cornerAngle 指定有限 PEC 折板的开角，单位为度。180 为平板；
% 折板棱沿局部 X，以棱中点为原点，开口朝 +Z；每翼宽为 widthY/2。
arguments
    frequency (1,1) double {mustBePositive,mustBeFinite}
    lengthX (1,1) double {mustBePositive,mustBeFinite}
    widthY (1,1) double {mustBePositive,mustBeFinite}
    look (1,3) double {mustBeReal,mustBeFinite}
    alongTrack (1,3) double {mustBeReal,mustBeFinite}
    maxEdge (1,1) double {mustBePositive,mustBeFinite} = 299792458/(10*frequency)
    cornerAngle (1,1) double {mustBePositive,mustBeLessThanOrEqual(cornerAngle,180)} = 180
end
assert(norm(look)>0 && norm(alongTrack)>0,'视线和航向都必须有方向。');
d = look/norm(look);
h = alongTrack-dot(alongTrack,d)*d;
assert(norm(h)>1e-6*norm(alongTrack),'视线与航向平行，无法定义正侧视 H 基底。');
h = h/norm(h);
basis = [h; cross(d,h)];
if cornerAngle == 180
    plate = reflector('Exciter',[],'GroundPlaneLength',lengthX,'GroundPlaneWidth',widthY);
else
    plate = reflectorCorner('Exciter',[],'CornerAngle',cornerAngle, ...
        'GroundPlaneLength',lengthX,'GroundPlaneWidth',widthY);
end
wave = planeWaveExcitation('Element',plate,'Direction',d,'Polarization',h);
[~] = mesh(wave,'MaxEdgeLength',maxEdge);
lambda = 299792458/frequency;
range = max(1000*lambda,100*(lengthX^2+widthY^2)/lambda);
S = complex(zeros(2));
for tx = 1:2
    wave.Polarization = basis(tx,:);
    e = EHfields(wave,frequency,-range*d.');
    S(:,tx) = basis*e * (range*exp(2i*pi*mod(range/lambda,1)));
end
residual = abs(S(1,2)-S(2,1))/max(norm(S,'fro'),realmin);
end
