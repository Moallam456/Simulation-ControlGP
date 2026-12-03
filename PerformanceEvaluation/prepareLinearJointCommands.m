function kernel = prepareLinearJointCommands(t,q,~,~)
%PREPARELINEARJOINTCOMMANDS Store the original joint knots and interval slopes.
kernel.t = t(:);
kernel.q = q;
kernel.h = diff(kernel.t);
kernel.slope = diff(q,1,1)./kernel.h;
end
