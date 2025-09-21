clear all
clc
close all



%% map and initialize

start=[1 1];
goal=[20 20];
step_size=0.1; % for forward moving
sens=0.1; % sensor range
max_iter=100000; 
%% obstcales
obs=[4.5,3,2;
    3,12,2;
    15,15,3];
%% 
current_pos=start;
path=start;
iteration_count=0;
total_dist=0;

% main loop
while   iteration_count<max_iter && norm(current_pos-goal)>sens
% to set upper limit on iterations
    iteration_count=iteration_count+1;
    
    prev_pos=current_pos;
% heading to goal and moving forward
    heading=(goal-current_pos)/norm(goal-current_pos);
    next_pos=current_pos+heading*step_size;

% obstacle hit
    hit=false;
    for i=1:size(obs,1)
        obst_c=obs(i,1:2);
        obst_r=obs(i,3);

        if norm(next_pos-obst_c)<=obst_r
            hit=true;
            break;
        end
    end
    

    if hit
% determine closest obs
        min_dist=inf;
        closest_obs=[];

        for i=1:size(obs,1)
            obst_c=obs(i,1:2);
            obst_r=obs(i,3);
            dist_to_obs=norm(current_pos-obst_c)-obst_r;

            if dist_to_obs<min_dist
                min_dist=dist_to_obs;
                closest_obs=obs(i,:);
            end

        end

        obst_c=closest_obs(1:2);
        obst_r=closest_obs(3);

% follow obstacle
        vec_to_obs=obst_c-current_pos;
        tangent_dir=[-vec_to_obs(2),vec_to_obs(1)];
        tangent_dir=tangent_dir/norm(tangent_dir);

        next_pos=current_pos+step_size*tangent_dir;

        dist_to_centre=norm(next_pos-obst_c);
        if abs(dist_to_centre-obst_r)>step_size/2
            new_head=(next_pos-obst_c)/dist_to_centre;
            next_pos=obst_c+obst_r*new_head;
        end
    end
%path_updte
    current_pos=next_pos;
    path=[path;current_pos];

    step_dist=norm(current_pos-prev_pos);
    total_dist=total_dist+step_dist;
% stopping
    if norm(current_pos-goal)<=sens
        break;
    end

end

%plots
plot(start(1),start(2), 'o','MarkerSize',10, 'Color',"b");
hold on
plot(goal(1),goal(2), '*','MarkerSize',10, 'Color',"r");
alpha=linspace(0,2*pi,500);
for i = 1:size(obs, 1)
        x=obs(i,1)+obs(i,3)*cos(alpha);
        y=obs(i,2)+obs(i,3)*sin(alpha);
        fill(x, y, 'r', 'FaceAlpha', 0.3, 'EdgeColor', 'r');
end

plot(path(:,1),path(:,2),'-', 'LineWidth',1.5,"Color","g");

xlabel('X position');
ylabel('Y position');

grid on
axis([0 25 0 25])
hold off
fprintf("length of path: %f \n",total_dist)
