function col=world_col(Q)
% Collision test for the REVISED map. Returns 1 = collision, 0 = free.
    col=1;
    if((Q(1)<200 & Q(1)>0)&(Q(2)<200 & Q(2)>0))
        %%WORLD (CHANGED: obstacles of the revised homework)
        %rectangle definitions [x,y,w,h]  x,y=bottom left corner  w,h=width,height
        A=[0 0 200 10];     % bottom wall
        B=[0 190 200 10];   % top wall
        C=[0 10 10 180];    % left wall
        D=[190 10 10 180];  % right wall
        E=[70 10 60 20];    % block below the horizontal corridor
        F=[70 50 60 20];    % block above the horizontal corridor
        G=[70 70 120 120];  % large block in the upper right
        H=[50 70 20 60];    % block on the right of the vertical corridor
        I=[10 70 20 60];    % block on the left of the vertical corridor

        %vertices  1:bottom left, 2:bottom right, 3: top right, 4: top left
        A1=[A(1) A(2)];A2=[A(1)+A(3) A(2)];A3=[A(1)+A(3) A(2)+A(4)];A4=[A(1) A(2)+A(4)];
        B1=[B(1) B(2)];B2=[B(1)+B(3) B(2)];B3=[B(1)+B(3) B(2)+B(4)];B4=[B(1) B(2)+B(4)];
        C1=[C(1) C(2)];C2=[C(1)+C(3) C(2)];C3=[C(1)+C(3) C(2)+C(4)];C4=[C(1) C(2)+C(4)];
        D1=[D(1) D(2)];D2=[D(1)+D(3) D(2)];D3=[D(1)+D(3) D(2)+D(4)];D4=[D(1) D(2)+D(4)];
        E1=[E(1) E(2)];E2=[E(1)+E(3) E(2)];E3=[E(1)+E(3) E(2)+E(4)];E4=[E(1) E(2)+E(4)];
        F1=[F(1) F(2)];F2=[F(1)+F(3) F(2)];F3=[F(1)+F(3) F(2)+F(4)];F4=[F(1) F(2)+F(4)];
        G1=[G(1) G(2)];G2=[G(1)+G(3) G(2)];G3=[G(1)+G(3) G(2)+G(4)];G4=[G(1) G(2)+G(4)];
        H1=[H(1) H(2)];H2=[H(1)+H(3) H(2)];H3=[H(1)+H(3) H(2)+H(4)];H4=[H(1) H(2)+H(4)];
        I1=[I(1) I(2)];I2=[I(1)+I(3) I(2)];I3=[I(1)+I(3) I(2)+I(4)];I4=[I(1) I(2)+I(4)];

        %%OBJECT : Q = [x, y, theta] of the robot centre
        Qw=30;Qh=10; % object width and height

        %vertices before rotation
        Qv=[Q(1)-Qw/2 Q(2)-Qh/2;Q(1)+Qw/2 Q(2)-Qh/2;Q(1)+Qw/2 Q(2)+Qh/2;Q(1)-Qw/2 Q(2)+Qh/2];
        Qt=[Q(1);Q(2);0]; % object at zero rotation with center at Q(1) and Q(2)
        theta = Q(3)*pi/180;
        R=[cos(theta) -sin(theta) Q(1);sin(theta) cos(theta) Q(2);0 0 1];
        OA1=[Qv(1,1);Qv(1,2);1];OA2=[Qv(2,1);Qv(2,2);1];OA3=[Qv(3,1);Qv(3,2);1];OA4=[Qv(4,1);Qv(4,2);1];
        %vertices after rotation
        A1n=R*(OA1-Qt);A2n=R*(OA2-Qt);A3n=R*(OA3-Qt);A4n=R*(OA4-Qt);

        collide=0;
        %%COLLISION DETECTION by separating axis theorem
        if(collision(A1n,A2n,A3n,A4n,A1,A2,A3,A4)&collision(A1,A2,A3,A4,A1n,A2n,A3n,A4n))
            collide=1;      % collides with A
        end
        if(collision(A1n,A2n,A3n,A4n,B1,B2,B3,B4)&collision(B1,B2,B3,B4,A1n,A2n,A3n,A4n))
            collide=1;      % collides with B
        end
        if(collision(A1n,A2n,A3n,A4n,C1,C2,C3,C4)&collision(C1,C2,C3,C4,A1n,A2n,A3n,A4n))
            collide=1;      % collides with C
        end
        if(collision(A1n,A2n,A3n,A4n,D1,D2,D3,D4)&collision(D1,D2,D3,D4,A1n,A2n,A3n,A4n))
            collide=1;      % collides with D
        end
        if(collision(A1n,A2n,A3n,A4n,E1,E2,E3,E4)&collision(E1,E2,E3,E4,A1n,A2n,A3n,A4n))
            collide=1;      % collides with E
        end
        if(collision(A1n,A2n,A3n,A4n,F1,F2,F3,F4)&collision(F1,F2,F3,F4,A1n,A2n,A3n,A4n))
            collide=1;      % collides with F
        end
        if(collision(A1n,A2n,A3n,A4n,G1,G2,G3,G4)&collision(G1,G2,G3,G4,A1n,A2n,A3n,A4n))
            collide=1;      % collides with G
        end
        if(collision(A1n,A2n,A3n,A4n,H1,H2,H3,H4)&collision(H1,H2,H3,H4,A1n,A2n,A3n,A4n))
            collide=1;      % collides with H
        end
        if(collision(A1n,A2n,A3n,A4n,I1,I2,I3,I4)&collision(I1,I2,I3,I4,A1n,A2n,A3n,A4n))
            collide=1;      % collides with I
        end

        if(collide==0)
            col=0;
        else
            col=1;
        end
    else
        col=1;
    end
end
