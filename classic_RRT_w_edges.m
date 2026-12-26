% REVISED HW4 : RRT for a 30 x 10 rectangular robot, configuration [x, y, theta]
% world_col.m : collision detection function (revised map)
% collision.m : used by world_col.m (separating axis test)
% plot_tree.m : plotting function (revised map)

function classic_RRT
%% Initialization
    clc
    tic;                % keeping record of program starting time
    N=1e+10;            % Define number of samples
    Qi=[165 40 90];     % CHANGED: initial node [x,y,theta] of the revised homework
    Qg=[40 160 0];      % CHANGED: final node [x,y,theta] of the revised homework
    G=[   ];            % Array to store valid nodes
    G=[G;Qi];           % First node appended in the array
    wxy=2;              % Relative weight on linear distance in calculating distance between two nodes
    wth=1;              % Relative weight on angular distance in calculating distance between two nodes

    d=1000;             % initializing a temporary distance variable
    Qnear=[5000 5000 5000];      % initializing variable to hold Qnear
    parent=[1];         % index of the parent of each node. Parent of Qi is Qi itself.
    near_node=1;        % initializing index of Qnear
    found=0;            % initializing terminating flag
    Qnew=[5000 5000 5000];       % initializing variable to hold Qnew
    steps=10;           % smallest number of collision checks on one edge
                        % (also the number of robots drawn on each edge of the path)
    t_step=1/steps;
    edge=[0];           % initializing array to store edge information

    % CHANGED: stop at once if the start or the goal is inside an obstacle
    if(world_col(Qi)==1 || world_col(Qg)==1)
        error('The start or the goal collides with an obstacle. Check the map.');
    end

%% Starting RRT
% based on algorithm described in figure 5.21 of Steven LaValle's book
    for i=1:N
        % coin toss: 99 % random configuration, 1 % the goal itself
        coin=rand(1)*100;
        if(coin<=99)
            x=rand(1)*200;y=rand(1)*200;theta=rand(1)*180;
            Qrand=[x y theta];  % Random Configuration, Qrand
        else
            Qrand=Qg;           % try to connect the tree to the goal
        end

        %Qnear<--NEAREST_VERTEX(G,Qrand)
        d=1000;
        [n,m]=size(G);
        Qnear=G(1,1:m);
        near_node=1;
        for j=1:n
            rho=metric(G(j,1:m),Qrand,wxy,wth);
            if(rho<d)
                Qnear=G(j,1:m);
                d=rho;
                near_node=j;
            end
        end

        %Qnew<--Stopping Configuration (Qnear, Qrand)
        % CHANGED: the number of checks now depends on the length of the edge:
        % at least one check every 2 units of distance and every 3 degrees of rotation.
        % (The old code used 10 checks on every edge, however long it was.)
        dist=sqrt((Qrand(1)-Qnear(1))^2+(Qrand(2)-Qnear(2))^2);
        dth=abs(Qrand(3)-Qnear(3));
        nchk=max(steps,ceil(max(dist/2,dth/3)));
        smax=0;                 % index of the last collision-free check
        for s=1:nchk            % stepping from Qnear towards Qrand
            t=s/nchk;
            xtemp=(1-t)*Qnear(1)+(t)*Qrand(1);
            ytemp=(1-t)*Qnear(2)+(t)*Qrand(2);
            theta_temp=(1-t)*Qnear(3)+(t)*Qrand(3);
            Qtemp=[xtemp ytemp theta_temp];
            if(world_col(Qtemp)==0)             % if no collision
                smax=s;
                Qnew=Qtemp;
            else                                % if collision
                break
            end
        end

        % if any collision free node found between Qnear and Qrand, add node & edge
        if(smax~=0)
            if(smax==nchk)                % we reached Qrand itself
                Qnew=Qrand;
            end
            G=[G;Qnew];                   % add the new node
            parent=[parent;near_node];    % add edge between Qnear and the new node
            edge=[edge;1];                % the whole edge parent -> node is collision free
            if(smax==nchk && isequal(Qrand,Qg))   % CHANGED: clear test "the goal was reached"
                found=1
                Qnew
                Qg
                break;                    % terminate if goal node is added
            end
        end
    end
    % END OF RRT
    toc             % prints total runtime in seconds
    i               % prints the total number of iterations
    [n,m]=size(G)   % prints size of tree

%%  PLOT THE PATH
    % plotting the tree in reverse order: from goal to initial node
    blue=[135 206 250]/255;
    purple=[51 0 102]/255;
    orange=[255 128 0]/255;
    delay=0.001; % pause interval for plotting nodes in the path.
    if (found==1)
        % CHANGED: collect the whole path, from the goal node (last row of G) back to the start
        idx=n;                          % the goal is the last node that was added
        route=idx;
        while(idx~=1)
            idx=parent(idx);            % go to the parent
            route=[route idx];            % remember it
        end
        np=length(route);                % number of nodes on the path

        % 1) draw the edges first (orange): robots between each node and its parent
        for p=1:np-1
            Qa=G(route(p+1),1:m);        % parent
            Qb=G(route(p),1:m);          % child
            len=sqrt((Qb(1)-Qa(1))^2+(Qb(2)-Qa(2))^2);
            nd=max(1,ceil(max(len/8,abs(Qb(3)-Qa(3))/10)));   % one robot every 8 units or 10 degrees
            for s=1:nd-1
                tt=s/nd;
                plot_tree((1-tt)*Qa+tt*Qb,orange);
            end
        end

        % 2) draw the nodes on top (blue), so that they stay visible
        for p=2:np-1
            plot_tree(G(route(p),1:m),blue);
            pause(delay);
        end

        % 3) draw the start (yellow) and the goal (purple) last
        plot_tree(Qi,'y');
        plot_tree(Qg,purple);
        title(sprintf('RRT path: %d nodes on the path, %d iterations, tree size %d',np,i,n));
    end
end

%% Function to calculate distance between two nodes
function d=metric(Q1,Q2,wxy,wth) %points, x-y weight, theta weight
x1=Q1(1);x2=Q2(1);
y1=Q1(2);y2=Q2(2);
theta1=Q1(3);theta2=Q2(3);
if (theta1>90)
    theta1=180-theta1;
end
if (theta2>90)
    theta2=180-theta2;
end

d=wxy*sqrt((x1-x2)^2+(y1-y2)^2)+wth*abs(theta1-theta2);

end
