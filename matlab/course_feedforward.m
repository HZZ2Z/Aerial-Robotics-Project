function ref = course_feedforward(ref, d, P)
%COURSE_FEEDFORWARD Adjust the reference using the smoothed disturbance estimate.
%   d contains three NED vectors: acceleration disturbance, its rate and
%   its second derivative. The baseline passes the input reference through.
if P.ff_wind
    % 将扰动加速度及其一、二阶导数旋转到参考航向坐标系下
    c = cos(ref(10)); s = sin(ref(10));
    Rt = [c, s; -s, c];
    G = [0, -1; 1, 0];
    dh = Rt*d(1:2);
    dhd = Rt*d(4:5) - ref(11)*G*dh;
    dhdd = Rt*d(7:8) - 2*ref(11)*G*dhd - ref(12)*G*dh + ref(11)^2*dh;
    % 水平扰动加速度通过重力倒数映射为前馈滚转/俯仰倾角增量及其角速率、角加速度增量
    correction = G/P.g;
    ref(9) = -d(3);
    ref(13:14) = correction*dh;
    ref(15:16) = correction*dhd;
    ref(17:18) = correction*dhdd;
end
end
