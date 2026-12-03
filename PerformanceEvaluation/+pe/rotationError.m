function e=rotationError(A,B,n)
assert(size(A,1)==3 && size(A,2)==3 && size(A,3)==n && isequal(size(A),size(B)),'Rotation dimensions');
e=zeros(n,1);
for k=1:n
    a=A(:,:,k); b=B(:,:,k);
    assert(all(isfinite([a b]),'all') && norm(a'*a-eye(3),'fro')<1e-6 && norm(b'*b-eye(3),'fro')<1e-6 && abs(det(a)-1)<1e-6 && abs(det(b)-1)<1e-6,'Invalid rotation');
    R=a'*b; s=norm([R(3,2)-R(2,3),R(1,3)-R(3,1),R(2,1)-R(1,2)])/2;
    e(k)=atan2d(s,max(-1,min(1,(trace(R)-1)/2)));
end
end
