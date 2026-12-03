function memory = resolutionMemoryTable(rows)
%RESOLUTIONMEMORYTABLE Expand each payload estimate in bytes and binary KiB.
memory = table();
for name = ["KnotsQ","KnotsQV","KnotsQVA","Coefficients","Commands"]
    n = height(rows);
    block = rows(:,{'Trajectory','Planning_ms','Method','Status','Knots','Commands'});
    block.Representation = repmat(name,n,1);
    block.Float32Bytes = rows.(name+"_f32_B");
    block.Float32KiB = block.Float32Bytes/1024;
    block.Float64Bytes = rows.(name+"_f64_B");
    block.Float64KiB = block.Float64Bytes/1024;
    block.OptionalStopIndexBytes = rows.StopMetadata_B;
    if name=="Commands", block.OptionalStopIndexBytes(:)=0; end
    block.MATLABArraysBytes = rows.("MATLAB"+name+"_B");
    memory = [memory;block]; %#ok<AGROW>
end
end
