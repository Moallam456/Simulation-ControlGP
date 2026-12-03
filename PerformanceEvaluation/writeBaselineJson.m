function writeBaselineJson(file,value)
%WRITEBASELINEJSON Write experiment metadata as UTF-8 JSON.
[id,message] = fopen(file,'w','n','UTF-8');
assert(id>=0,'Performance:MetadataFile','%s',message);
cleanup = onCleanup(@() fclose(id));
fprintf(id,'%s\n',jsonencode(value,PrettyPrint=true));
end
