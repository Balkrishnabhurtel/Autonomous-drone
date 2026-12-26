function col=plot_tree(Q,color)
% Draws the REVISED map and the robot at configuration Q = [x, y, theta].
    axis('equal')
    axis([0 200 0 200])         % CHANGED: show exactly the map, 0 to 200
    %%WORLD (CHANGED: obstacles of the revised homework, the same as in world_col.m)
    %rectangle definitions [x,y,w,h]  x,y=bottom left corner  w,h=width,height
    A=[0 0 200 10];B=[0 190 200 10];C=[0 10 10 180];D=[190 10 10 180];
    E=[70 10 60 20];F=[70 50 60 20];G=[70 70 120 120];H=[50 70 20 60];I=[10 70 20 60];
    %plot rectangles
    rectangle('Position',A,'facecolor','k')
    rectangle('Position',B,'facecolor','k')
    rectangle('Position',C,'facecolor','k')
    rectangle('Position',D,'facecolor','k')
    rectangle('Position',E,'facecolor','k')
    rectangle('Position',F,'facecolor','k')
    rectangle('Position',G,'facecolor','k')
    rectangle('Position',H,'facecolor','k')
    rectangle('Position',I,'facecolor','k')
    %%OBJECT
    Qw=30;Qh=10; % object width and height
    %vertices before rotation
    Qv=[Q(1)-Qw/2 Q(2)-Qh/2;Q(1)+Qw/2 Q(2)-Qh/2;Q(1)+Qw/2 Q(2)+Qh/2;Q(1)-Qw/2 Q(2)+Qh/2];
    Qt=[Q(1);Q(2);0];   % object at zero rotation with center at Q(1) and Q(2)
    theta = Q(3)*pi/180;
    R=[cos(theta) -sin(theta) Q(1);sin(theta) cos(theta) Q(2);0 0 1];
    OA1=[Qv(1,1);Qv(1,2);1];OA2=[Qv(2,1);Qv(2,2);1];OA3=[Qv(3,1);Qv(3,2);1];OA4=[Qv(4,1);Qv(4,2);1];
    %vertices after rotation
    A1n=R*(OA1-Qt);A2n=R*(OA2-Qt);A3n=R*(OA3-Qt);A4n=R*(OA4-Qt);
    %plot object
    rect.Vertices=[A1n(1) A1n(2);A2n(1) A2n(2);A3n(1) A3n(2);A4n(1) A4n(2)];
    oc=color;
    rect.faces=[1 2 3 4];
    patch(rect,'Vertices',rect.Vertices,'FaceColor',oc); %plot object
    hold on
    plot(Q(1),Q(2),'wx')
    hold off
end
