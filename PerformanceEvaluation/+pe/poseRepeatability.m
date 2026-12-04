function r=poseRepeatability(target,positions,targetR,rotations)
%POSEREPEATABILITY ISO 9283 7.2/7.3 on valid attained settled poses.
r=struct('status',"unavailable",'reason',"At least two valid settled repetitions required",'APp_mm',NaN,'RPp_mm',NaN);
if size(positions,1)<2 || any(~isfinite(positions),'all'), return; end
[ap,rp]=pe.poseMetrics(target,positions);
r.status="available"; r.reason="";
r.APp_mm=1000*ap; r.RPp_mm=1000*rp;
r.signedAPxyz_mm=1000*(mean(positions,1)-target);
r.angular=struct('componentStatus',"unavailable",'reason',"Complete commanded and attained rotations required");
if nargin>=4 && ~isempty(targetR) && size(rotations,3)==size(positions,1) && all(isfinite(rotations),'all')
    r.angular=pe.angularSummary(targetR,rotations);
end
end
