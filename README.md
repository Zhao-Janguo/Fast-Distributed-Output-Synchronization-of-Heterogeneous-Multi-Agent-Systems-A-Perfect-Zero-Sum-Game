# Fast-Distributed-Output-Synchronization-of-Heterogeneous-Multi-Agent-Systems-A-Perfect-Zero-Sum-Game
Simulation Example
function [] = code
clc;
clear;


%% 领导者动态
A0 =  [0      1;
      -1      0];
 
  eig(A0);
  
C0 = [1    0];


%% 跟随者动态

% agent 1
A1 = [0      1;
     -5     -1];
B1 = [0;
      2];
C1 = [1   0];

% agent 2
A2 = [0      1;
     -5     -1];
B2 = [0;
      2];
C2 = [1   0];

% agent 3
A3 = [0      1;
     -5     -1];
B3 = [0;
      2];
C3 = [1   0];

% agent 4
A4 = [0      1      0;
      0      0      1;
      1      1      1];
B4 = [0;
      0;
      1];
C4 = [1   0    0];

% agent 5
A5 = 0;
B5 = 1;
C5 = 1;
  
%% 领接矩阵
%邻接矩阵
AA = [0      0      0      0      0;
      0      0      0      0      0;
      1      0      0      0      0;
      0.5    0.5    0      0      0;
      0      0.5    0.5    0      0];
        
%入度矩阵
DD = diag([0  0  1  1 1]);

%固定矩阵
GG = diag([1  1  0  0 0 ]);

%拉布拉斯矩阵
L = DD - AA;

eig(AA);
  
%% 内模矩阵
G1 =  [0     1;
      -1     0];
G2 = [0;
      1];

%% 控制协议设计
  
%求解智能体1的GARE方程
A1a = [A1     zeros(2,2);
       G2*C1  G1];
B1a = [B1;
       zeros(2,1)];
D1a = [zeros(2,1);
       G2];
C1a = [0  0  1   0];
gamma = 2;
gamma1 = gamma;
Q = 1;
Q1 = C1a'*Q*C1a;
Rc  = 0.35;
R = Rc;
ebc = 0.01;
ebc1 = ebc*ebc*ebc*ebc*ebc*ebc;
R1 = ebc1*R;
A = A1a;
B = [B1a  D1a];
R = [R1   0;
     0  -gamma1*gamma1];
Q = Q1; 
[PP1,XX1,KK1] = care(A,B,Q,R);

%求解智能体2的GARE方程
A2a = [A2     zeros(2,2);
       G2*C2  G1];
B2a = [B2;
       zeros(2,1)];
D2a = [zeros(2,1);
       G2];
C2a = [0  0  1   0];
gamma2 = gamma;
Q = 1;
Q2 = C2a'*Q*C2a;
ebc2 = ebc*ebc*ebc*ebc*ebc*ebc;
R = Rc;
R2 = ebc2*R;
A = A2a;
B = [B2a  D2a];
R = [R2   0;
     0  -gamma2*gamma2];
Q = Q2; 
[PP2,XX2,KK2] = care(A,B,Q,R);

%求解智能体3的GARE方程
A3a = [A3     zeros(2,2);
       G2*C3  G1];
B3a = [B3;
       zeros(2,1)];
D3a = [zeros(2,1);
       G2];
C3a = [0  0  1   0];
gamma3 = gamma;
Q = 1;
Q3 = C3a'*Q*C3a;
ebc3 = ebc*ebc*ebc*ebc*ebc*ebc;
R = Rc;
R3 = ebc3*R;
A = A3a;
B = [B3a  D3a];
R = [R3   0;
     0  -gamma3*gamma3];
Q = Q3; 
[PP3,XX3,KK3] = care(A,B,Q,R);

% 求解智能体4的GARE方程
A4a = [A4     zeros(3,2);
       G2*C4     G1];  
B4a = [B4;
       zeros(2,1)];   
D4a = [zeros(3,1);
       G2];   
C4a = [0  0  0   1   0];
gamma4 = gamma;
Q = 1;
Q4 = C4a'*Q*C4a;
ebc4 = ebc*ebc*ebc*ebc*ebc*ebc;
R = Rc;
R4 = ebc4*R;
A = A4a;
B = [B4a  D4a];
R = [R4   0;
     0  -gamma4*gamma4];
Q = Q4; 
[PP4,XX4,KK4] = care(A,B,Q,R);

%求解智能体5的GARE方程
A5a = [A5     zeros(1,2);
       G2*C5  G1];      
B5a = [B5;
       zeros(2,1)];      
D5a = [zeros(1,1);
       G2];   
C5a = [0  1   0];
gamma5 = gamma;
Q = 1;
Q5 = C5a'*Q*C5a;
ebc5 = ebc*ebc*ebc*ebc*ebc*ebc;
R = Rc;
R5 = ebc5*R;
A = A5a;
B = [B5a  D5a];
R = [R5   0;
     0  -gamma5*gamma5];
Q = Q5; 
[PP5,XX5,KK5] = care(A,B,Q,R)


%% 画图

Duu=[];
Dtt=[];


% 初始条件
x0 = [1;0; 1;-1; 1;1; -1;1; 0.5;2;-2; 0.3; 0;0; 0;0; 0;0;  0;0; 0;0];
X = x0';
[tt,xx]=ode45(@mysys,[0 20],X(end,:)');

figure(1)
subplot(2,1,1)
plot(tt,xx(:,3), ...
     tt,xx(:,5), ...
     tt,xx(:,7), ...
     tt,xx(:,9), ...
     tt,xx(:,12),...
     tt,xx(:,1), 'Linewidth',1.5)
%axis([0,10,-100,200])
legend('y_1','y_2','y_3','y_4','y_5','y_r')
xlabel('Time (s)')
grid on
hold on
subplot(2,1,2)
plot(tt,xx(:,3) - xx(:,1), ...
     tt,xx(:,5) - xx(:,1), ...
     tt,xx(:,7) - xx(:,1), ...
     tt,xx(:,9) - xx(:,1), ...
     tt,xx(:,12) - xx(:,1),'Linewidth',1.5)
%axis([0,10,-100,200])
legend('e_1','e_2','e_3','e_4','e_5')
xlabel('Time (s)')
grid on
hold on




figure(2)
plot(Dtt,Duu(1,:),'Linewidth',1.5)
%axis([0,10,-100,200])
% legend('||u||')
xlabel('Time (s)')






function dX = mysys(t,X)
         er = X(1:2);
         yr = C0*er;
         der = A0*er;
         
         x1 = X(3:4);
         y1 = C1*x1;
         e1 = y1 - yr;
         
         x2 = X(5:6);
         y2 = C2*x2;
         e2 = y2 - yr;
         
         x3 = X(7:8);
         y3 = C3*x3;
         e3 = y3 - yr;
         
         x4 = X(9:11);
         y4 = C4*x4;
         e4 = y4 - yr;               
       
         x5 = X(12);
         y5 = C5*x5;
         e5 = y5 - yr;
         
         em = (L + GG)*[e1,e2,e3,e4,e5]';
         
         z1 = X(13:14);
         dz1 = G1*z1 + G2*em(1);
         
         z2 = X(15:16);
         dz2 = G1*z2 + G2*em(2);        
      
         z3 = X(17:18);
         dz3 = G1*z3 + G2*em(3);
         
         z4 = X(19:20);
         dz4 = G1*z4 + G2*em(4);
         
         z5 = X(21:22);
         dz5 = G1*z5 + G2*em(5);               
         
         u1 = -KK1(1,1:2)*x1 -KK1(1,3:4)*z1;
         u2 = -KK2(1,1:2)*x2 -KK2(1,3:4)*z2;
         u3 = -KK3(1,1:2)*x3 -KK3(1,3:4)*z3;        
         u4 = -KK4(1,1:3)*x4 -KK4(1,4:5)*z4;                    
         u5 = -KK3(1,1)*x5 -KK5(1,2:3)*z5;
         
        u = [u1;u2;u3;u4;u5];

        Duu=[Duu,u];
        Dtt=[Dtt,t]; 


        dx1 = A1*x1 + B1*u1;
        dx2 = A2*x2 + B2*u2;
        dx3 = A3*x3 + B3*u3;
        dx4 = A4*x4 + B4*u4;
        dx5 = A5*x5 + B5*u5;

        dX=[der;dx1;dx2;dx3;dx4;dx5;dz1;dz1;dz3;dz4;dz5];
end
  

end
