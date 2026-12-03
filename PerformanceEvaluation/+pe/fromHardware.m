function d = fromHardware(aligned,path,status)
%FROMHARDWARE Prepare aligned physical measurements for pe.evaluate.
% aligned.t is strictly increasing in seconds. pDesired and pActual are
% N-by-3 base-frame TCP in metres. Preserve optional canonical channels
% in SI, and supply rotation matrices already aligned with measurement time.
arguments
    aligned (1,1) struct
    path (1,1) struct
    status (1,1) string {mustBeMember(status,["complete","incomplete","timeout","unknown"])}
end
d = aligned;
d.path = path;
d.source = "hardware";
d.status = status;
end
