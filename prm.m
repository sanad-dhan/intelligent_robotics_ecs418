clear all
clc
close all



%% map and initialize

start=[1 1];
goal=[20 20];
step_size=0.1;
max_iter=1000;
k_neighbor=8;

%% obstcales
obs=[4.5,3,2;
    3,12,2;
    15,15,3];
%% random node generation and check if in obstacle
nodes=start;
while size(nodes,1)<max_iter
    point=[rand()*20,rand()*20];
    if ~point_in_obs(point, obs)
        nodes=[nodes; point];
    end
end
nodes=[nodes; goal];

connection=[];

for i=1:size(nodes,1)

    dist=sqrt((nodes(:,1)-nodes(i,1)).^2+(nodes(:,2)-nodes(i,2)).^2);
    [~,sorted_idx]=sort(dist);
    available_nbs=length(sorted_idx)-1;
    actual_nbs=min(k_neighbor,available_nbs);
    neighbors=sorted_idx(2:actual_nbs+1);

    for j=1:length(neighbors)
        neighbor_idx=neighbors(j);
        if path_clear(nodes(i,:), nodes(neighbor_idx,:), obs)
            connection=[connection;i neighbor_idx];
        end
    end
end
% till here graph formed
% next we find path

start_idx=1;
goal_idx=size(nodes,1);

queue=start_idx;
visited=false(size(nodes,1),1);
visited(start_idx)=true;
parent=zeros(size(nodes,1),1);

while ~isempty(queue)
    current=queue(1);
    queue(1)=[];
    if current==goal_idx
        break;
    end

    for i=1:size(connection,1)
        if connection(i,1)==current && ~visited(connection(i,2))
            visited(connection(i,2))=true;
            parent(connection(i,2))=current;
            queue=[queue; connection(i,2)];
        elseif connection(i,2)==current && ~visited(connection(i,1))
            visited(connection(i,1))=true;
            parent(connection(i,1))=current;
            queue=[queue;connection(i,1)];
        end
    end
end

if parent(goal_idx)~=0
    path=[];
    current=goal_idx;
    while current~=0
        path=[nodes(current,:);path];
        current=parent(current);
    end
else
    path=[];
    fprintf('No path found\n');
end
% path length calc
path_length = 0;
    for i=1:size(path,1)-1
        segment_length=norm(path(i+1,:)-path(i,:));
        path_length=path_length+segment_length;
    end
fprintf('Path found Length: %.2f \n', path_length);
%plots

figure;
hold on
axis([0 20 0 20]);
alpha=linspace(0,2*pi,500);
for i = 1:size(obs, 1)
        x=obs(i,1)+obs(i,3)*cos(alpha);
        y=obs(i,2)+obs(i,3)*sin(alpha);
        fill(x, y, 'r', 'FaceAlpha', 0.3, 'EdgeColor', 'r');
end

plot(nodes(:,1),nodes(:,2),'k.','MarkerSize',5);
for i=1:size(connection,1)
    node1=nodes(connection(i,1),:);
    node2=nodes(connection(i,2),:);
    plot([node1(1) node2(1)],[node1(2) node2(2)],'g-','LineWidth',0.75);
end
plot(start(1), start(2), 'go', 'MarkerSize', 10);
plot(goal(1), goal(2), 'ro', 'MarkerSize', 10);

if ~isempty(path)
    plot(path(:,1), path(:,2), 'b-', 'LineWidth', 3);
    plot(path(:,1), path(:,2), 'bo', 'MarkerSize', 8);
end






%% func to check if point in obs
function in_obs=point_in_obs(point,obs)
in_obs=false;
for i=1:size(obs,1)
    dist=norm(point-obs(i,1:2));
    if dist<obs(i,3)
        in_obs=true;
        return;
    end
end
end

%% to check path is clear or not
function clear=path_clear(p1,p2,obs)
clear=true;
for t=0:0.01:1
    check_pt=p1+t*(p2-p1);
    if point_in_obs(check_pt,obs)
        clear=false;
        return;
    end
end
end