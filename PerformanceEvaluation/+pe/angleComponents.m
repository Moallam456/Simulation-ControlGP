function [e,valid] = angleComponents(desired,actual)
%ANGLECOMPONENTS Wrapped ZYX roll, pitch, yaw differences in radians.
[ad,vd]=angles(desired); [aa,va]=angles(actual);
valid=vd&va; e=atan2(sin(aa-ad),cos(aa-ad)); e(~valid,:)=NaN;
end

function [a,valid]=angles(r)
n=size(r,3);
pe.rotationError(r,r,n);
x=reshape(r(1,1,:),[],1); y=reshape(r(2,1,:),[],1);
h=hypot(x,y);
valid=h>1e-8;
a=[atan2(reshape(r(3,2,:),[],1),reshape(r(3,3,:),[],1)), ...
   atan2(-reshape(r(3,1,:),[],1),h),atan2(y,x)];
end
