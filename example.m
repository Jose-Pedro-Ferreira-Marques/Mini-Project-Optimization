r= [2.3	4.5	1.5	5.4	2.9	3.2];
s= [30	75	20	80	35	40];
c= [100 60];
n= length(r);
v= length(c);
fid = fopen('example.lp','wt');
fprintf(fid,'max: ');
for i=1:n
    fprintf(fid,'+ %.2f x%d ',r(i),i);
end
fprintf(fid,';\n');
for j=1:v
    for i=1:n
        fprintf(fid,'+ %.1f y%d_%d ',s(i),i,j);
    end
    fprintf(fid,'<= %.1f;\n',c(j));
end
for i=1:n
    for j=1:v
        fprintf(fid,'+ y%d_%d ',i,j);
    end
    fprintf(fid,'= x%d;\n',i);
end
for i=1:n
    fprintf(fid,'Bin x%d;\n',i);
end
for i=1:n
    for j=1:v
        fprintf(fid,'Bin y%d_%d;\n',i,j);
    end
end
fclose(fid);