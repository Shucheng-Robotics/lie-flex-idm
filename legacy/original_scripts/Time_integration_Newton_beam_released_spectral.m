function [T,q,q_dot,q_dot_dot] = Time_integration_Newton_beam_released_spectral(t,Const,Config)

T = t;
r_min = 1e-6;
Beta = 1/4; % interpolation 1/4; % valeur moyenne 1/6
Gamma = 1/2;

q(:,1)         = Const.q;
q_dot(:,1)     = Const.q_dot;
q_dot_dot(:,1) = Const.q_dot_dot;

q_0   = Const.q_0;
r_0   = Const.r_0;
eta_0 = Const.eta_0;
eta_dot_0 = Const.eta_dot_0;

qn_0   = Const.q_0;
rn_0   = Const.r_0;

% 
% %-------------- trace -----------------%
%     CI = [q_0;r_0;eta_0];
%     time = 0;
% 
%     [X X3] = ode45(@(t,y) Forward_eta(t,y,time,Const,Config),Config.X,CI,Config.option); % Solve ODE
% 
%     % Affectation des valeurs pour le trac?
% 
%     Xt = X3(:,5:7);
% 
%     % Trac?de la poutre dans l'espace 3D
% 
%     figure(1)
%     plot(Xt(:,1),Xt(:,3),'b','LineWidth',2)
%     grid on
%     axis equal
%     xlim([-Config.L Config.L])
%     ylim([-Config.L Config.L])
%     drawnow



for it_t = 1:max(size(t))-1
    
    time = t(it_t+1)
    
    Const.F1;
    
    Const.q     = q(:,it_t);
    Const.q_dot = q_dot(:,it_t);
    Const.q_dot_dot = q_dot_dot(:,it_t);
    
    [F_ad,Q_ad] = IDM_ORIN_spectral(q_0,r_0,eta_0,time,Const,Config);    
    Q_ad = 0*Q_ad + 0*Const.Dee*Const.q_dot + 0*Const.Kee*Const.q;
    F_ad = 0*F_ad;
    
    h = Config.dt;
    a = Gamma/(Beta*h);
    b = 1/(Beta*h^2);
    
    q_n = q(:,it_t);
    q_dot_n = q_dot(:,it_t);
    q_dot_dot_n = q_dot_dot(:,it_t);
    
% prediction k=0 dans ce cas
    q_np1_k = q_n + h*q_dot_n +(1/2 - Beta)*h^2*q_dot_dot_n;    
    q_dot_np1_k = q_dot_n +(1 - Gamma)*h*q_dot_dot_n;  
    q_dot_dot_np1_k = 0*q_dot_dot_n;
    
    Const.q         = q_np1_k;
    Const.q_dot     = q_dot_np1_k;
    Const.q_dot_dot = q_dot_dot_np1_k;
    
    eta_0 = Const.eta_0;
    eta_dot_0 = Const.eta_dot_0;
    
    Const.eta_0 = eta_0;
    Const.eta_dot_0 = eta_dot_0;
    
    
    [F0,Q_a,J] = TIDM_spectral(qn_0,rn_0,q_0,r_0,eta_0,eta_dot_0,a,b,time,Const,Config);
    F_ad = F0;
    Q_a = Q_a + Const.Dee*Const.q_dot + Const.Kee*Const.q;

    r = [F0;Q_a] - [F_ad;Q_ad];

    
%     if mod(time,0.5)==0
     if mod(0.5,0.5)==0
        
    %-------------- trace -----------------%
    CI = [q_0;r_0;eta_0];


    [X X3] = ode45(@(t,y) Forward_eta(t,y,time,Const,Config),Config.X,CI,Config.option); % Solve ODE

    % Affectation des valeurs pour le trac?

    Xt = (1/Config.L)*X3(:,5:7);
    Eta_Xt = X3(:,5:13);
 %% ���������
%     Energy_velocity=Eta_Xt(:,4).^2+Eta_Xt(:,6).^2;
%     Energy_gravity=Xt(:,3)*Const.Gamma_g;
%     Energy=sum(Energy_velocity(:))-sum(Energy_gravity(:));
%     End_amplitude = Xt(end,1);
%     
%  subplot(2, 1, 1)
% 
%     figure(1)
%     plot(time,End_amplitude,'ro')
%     hold on
%  subplot(2, 1, 2)


 
     % Trac?de la poutre dans l'espace 3D
 %    plot(time*5,Xt(end,1),'b','Marker','.','MarkerSize',5)

%     plot(Xt(end,1),Eta_Xt(end,4),'ro');
%     xlim([-Config.L Config.L]);
%     ylim([-100 100]);
%     axis equal;  % x �ᡢy ��� z ��ı���Ϊ 1
    
    
%   3D
%  plot3(Xt(:,1),Xt(:,2),Xt(:,3),'b','LineWidth',1)
%  zlabel('hight')
%  zlabel('highth')
%  xlim([0 10])
%    
%    
% time_new = (time/Config.L^2)*(Const.EI/(Const.rho_fluid*Const.pipe.A+Const.rho*Const.A))^0.5;
time
%% д�����
% fid = fopen('COSSEROOTdata_time12.5.txt', 'a');  % ���ļ�
% data = time_new;  % Ҫд������
% fprintf(fid, '%d\n', data);  % �����д���ļ�
% fclose(fid);  % �ر��ļ�
% 
% fid_y = fopen('COSSEROOTdata_time_y12.5.txt', 'a');  % ���ļ�
% data_y = Xt(end,1);  % Ҫд������
% fprintf(fid_y, '%d\n', data_y);  % �����д���ļ�
% fclose(fid_y);  % �ر��ļ�
%  Eta_Xt_v1 = X3(end,11);
%  Eta_Xend=Eta_Xt_v1*Config.L/((Const.EI/(Const.rho_fluid*Const.pipe.A+Const.rho*Const.A))^0.5);
%  Xt_end = Xt(end,1);


    width = 15;  % ��ȣ�������Ϊ��λ��
    height = 15;
    set(gcf, 'Units', 'inches', 'Position', [1, 1, width, height]);
%% XZ变形
% plot( -Xt(:,3),Xt(:,1),'Color', 'blue', 'LineWidth', 2.5) 

%% 末端位置
% plot( -Xt(end,1),Xt(end,2),'.','Color', 'blue', 'LineWidth', 2.5) 
% hold on
% %     hold on
% %     plot(Xt(end,1), Xt(end,2),'.', 'Color', 'red', 'LineWidth', 2) 
%    % hold on
%     
% %     hold off
% %     plot(Xt(:,2), Xt(:,3), 'Color', 'blue', 'LineWidth', 2)
%     grid on
%     axis equal
%     xlabel('$x$', 'Interpreter', 'latex','FontSize', 20); % 使用Latex插入希腊字母
%     ylabel('$z$', 'Interpreter', 'latex','FontSize', 20); % 使用Latex插入希腊字母
%     
%     
%     title(['t=',num2str(time,'%.3f'),'s'])
%     xlim([-0.6 0.6]);
%     ylim([-0.6 0.6]);
%     
%     set(gca, 'LineWidth', 2);
%     
%     drawnow

% % ĩ�˹켣��¼
% fid = fopen('D:/1-Projects/IMT projects/Garden pipe/code from Vincent/Dyn_Essai_release_Beam_Andrea-6.3/data_of_end_tip/data_test_Chaos/data_time_Xt_end1_12.txt', 'a');  % ���ļ�
% data = Xt(end,1);  % Ҫд������
% fprintf(fid, '%d\n', data);  % �����д���ļ�
% fclose(fid);  % �ر��ļ�
% 
% fid_y = fopen('D:/1-Projects/IMT projects/Garden pipe/code from Vincent/Dyn_Essai_release_Beam_Andrea-6.3/data_of_end_tip/data_test_Chaos/data_time_Xt_end2_12.txt', 'a');  % ���ļ�
% data_y = Xt(end,2);  % Ҫд������
% fprintf(fid_y, '%d\n', data_y);  % �����д���ļ�
% fclose(fid_y);  % �ر��ļ�
%% U8
% fid_Xi_X = fopen('D:/1-Projects/IMT projects/Garden pipe/code from Vincent/Dyn_Essai_release_Beam_Andrea-6.3/data_of_end_tip/data_of_paper_u8/data_time_Xt_Xend_8_ini4.txt', 'a');  % ���ļ�
% data_Xi_X = Xt(end,1);  % Ҫд������
% fprintf(fid_Xi_X, '%d\n', data_Xi_X);  % �����д���ļ�
% fclose(fid_Xi_X);  % �ر��ļ�
% 
% fid_Xi_Y = fopen('D:/1-Projects/IMT projects/Garden pipe/code from Vincent/Dyn_Essai_release_Beam_Andrea-6.3/data_of_end_tip/data_of_paper_u8/data_time_Xt_Yend_8_ini4.txt', 'a');  % ���ļ�
% data_Xi_Y = Xt(end,3);  % Ҫд������
% fprintf(fid_Xi_Y, '%d\n', data_Xi_Y);  % �����д���ļ�
% fclose(fid_Xi_Y);  % �ر��ļ�
% 
% fid_Xi_Z = fopen('D:/1-Projects/IMT projects/Garden pipe/code from Vincent/Dyn_Essai_release_Beam_Andrea-6.3/data_of_end_tip/data_of_paper_u8/data_time_Xt_Zend_8ini4.txt', 'a');  % ���ļ�
% data_Xi_Z = Xt(end,2);  % Ҫд������
% fprintf(fid_Xi_Z, '%d\n', data_Xi_Z);  % �����д���ļ�
% fclose(fid_Xi_Z);  % �ر��ļ�
% 
% %%
% fid_Xi_X_all = fopen('D:/1-Projects/IMT projects/Garden pipe/code from Vincent/Dyn_Essai_release_Beam_Andrea-6.3/data_of_end_tip/data_of_paper_u8/data_time_Xt_Xall_8_ini4.txt', 'a');  % ���ļ�
% data_Xi_Xall = Xt(:,1);  % Ҫд������
% fprintf(fid_Xi_X_all, '%d\n', data_Xi_Xall);  % �����д���ļ�
% fclose(fid_Xi_X_all);  % �ر��ļ�
% 
% fid_Xi_Y_all = fopen('D:/1-Projects/IMT projects/Garden pipe/code from Vincent/Dyn_Essai_release_Beam_Andrea-6.3/data_of_end_tip/data_of_paper_u8/data_time_Xt_Yall_8_ini4.txt', 'a');  % ���ļ�
% data_Xi_Yall = Xt(:,3);  % Ҫд������
% fprintf(fid_Xi_Y_all, '%d\n', data_Xi_Yall);  % �����д���ļ�
% fclose(fid_Xi_Y_all);  % �ر��ļ�
% 
% fid_Xi_Z_all = fopen('D:/1-Projects/IMT projects/Garden pipe/code from Vincent/Dyn_Essai_release_Beam_Andrea-6.3/data_of_end_tip/data_of_paper_u8/data_time_Xt_Zall_8_ini4.txt', 'a');  % ���ļ�
% data_Xi_Zall = Xt(:,2);  % Ҫд������
% fprintf(fid_Xi_Z_all, '%d\n', data_Xi_Zall);  % �����д���ļ�
% fclose(fid_Xi_Z_all);  % �ر��ļ�
% 
% saveas(gcf,['D:\1-Projects\IMT projects\Garden pipe\data\1paper\!Apicture\!initial_condition\U8\ini4\',num2str(time,'%.3f'),'.png'])
% 

%% U12
% fid_Xi_X = fopen('D:/1-Projects/IMT projects/Garden pipe/code from Vincent/1.1-simple_model-Dyn_Essai_release_Beam_Andrea-6.3/data_of_end_tip/data_of_paper_u10/data_time_Xt_Xend_10_ini3.txt', 'a');  % ���ļ�
% data_Xi_X = Xt(end,1);  % Ҫд������
% fprintf(fid_Xi_X, '%d\n', data_Xi_X);  % �����д���ļ�
% fclose(fid_Xi_X);  % �ر��ļ�
% 
% fid_Xi_Y = fopen('D:/1-Projects/IMT projects/Garden pipe/code from Vincent/1.1-simple_model-Dyn_Essai_release_Beam_Andrea-6.3/data_of_end_tip/data_of_paper_u10/data_time_Xt_Yend_10_ini3.txt', 'a');  % ���ļ�
% data_Xi_Y = Xt(end,3);  % Ҫд������
% fprintf(fid_Xi_Y, '%d\n', data_Xi_Y);  % �����д���ļ�
% fclose(fid_Xi_Y);  % �ر��ļ�
% 
% fid_Xi_Z = fopen('D:/1-Projects/IMT projects/Garden pipe/code from Vincent/1.1-simple_model-Dyn_Essai_release_Beam_Andrea-6.3/data_of_end_tip/data_of_paper_u10/data_time_Xt_Zend_10_ini3.txt', 'a');  % ���ļ�
% data_Xi_Z = Xt(end,2);  % Ҫд������
% fprintf(fid_Xi_Z, '%d\n', data_Xi_Z);  % �����д���ļ�
% fclose(fid_Xi_Z);  % �ر��ļ�

%%
fid_Xi_X_all = fopen('D:/1-Projects/IMT projects/Garden pipe/code from Vincent/1.1-simple_model-Dyn_Essai_release_Beam_Andrea-6.3/data_of_end_tip/data_of_paper_u4/data_time_Xt_Xall_4_ini4.txt', 'a');  % ���ļ�
data_Xi_Xall = Xt(:,1);  % Ҫд������
fprintf(fid_Xi_X_all, '%d\n', data_Xi_Xall);  % �����д���ļ�
fclose(fid_Xi_X_all);  % �ر��ļ�

fid_Xi_Y_all = fopen('D:/1-Projects/IMT projects/Garden pipe/code from Vincent/1.1-simple_model-Dyn_Essai_release_Beam_Andrea-6.3/data_of_end_tip/data_of_paper_u4/data_time_Xt_Yall_4_ini4.txt', 'a');  % ���ļ�
data_Xi_Yall = Xt(:,3);  % Ҫд������
fprintf(fid_Xi_Y_all, '%d\n', data_Xi_Yall);  % �����д���ļ�
fclose(fid_Xi_Y_all);  % �ر��ļ�

fid_Xi_Z_all = fopen('D:/1-Projects/IMT projects/Garden pipe/code from Vincent/1.1-simple_model-Dyn_Essai_release_Beam_Andrea-6.3/data_of_end_tip/data_of_paper_u4/data_time_Xt_Zall_4_ini4.txt', 'a');  % ���ļ�
data_Xi_Zall = Xt(:,2);  % Ҫд������
fprintf(fid_Xi_Z_all, '%d\n', data_Xi_Zall);  % �����д���ļ�
fclose(fid_Xi_Z_all);  % �ر��ļ�
% 
% saveas(gcf,['D:\1-Projects\IMT projects\Garden pipe\data\1paper\!Apicture\!initial_condition\U12\ini18\',num2str(time,'%.3f'),'.png'])

% ���
%          0.216974881426425                        16                         0          692.622823984526
%                       1000          4067998.35602155          20.9607527530114




% end
end

    %--------------------------------------------%
%affectation si r<r_min
    q_np1_kp1 = q_np1_k;
    q_dot_np1_kp1 = q_dot_np1_k;
    q_dot_dot_np1_kp1 = q_dot_dot_np1_k;

    %     norm(r(7:end));
%     k = 1;
%     figure(12)
%     plot(k,norm(r(7:end)),'r*')
%     hold on
%     grid on
    
    
    
    while norm(r(7:end)) > r_min        
                
%         Delta_q_k =  (-J(7:end,7:end) - a*Const.Dee - Const.Kee)\r(7:end); 
        Delta_q_k =  (-J - a*Const.Dee - Const.Kee)\r(7:end); 
        %
%         avec la partie locomoteur
%         Delta_q_k =  (-J - a*Const.Dee - Const.Kee)\r(7:end);

% mise ?jour
        q_np1_kp1 = q_np1_k + Delta_q_k;
        q_dot_np1_kp1 = q_dot_np1_k + (Gamma/(Beta*h))*Delta_q_k;
        q_dot_dot_np1_kp1 = q_dot_dot_np1_k + (1/(Beta*h^2))*Delta_q_k;

        Const.q         = q_np1_kp1;
        Const.q_dot     = q_dot_np1_kp1;
        Const.q_dot_dot = q_dot_dot_np1_kp1;

        [F0,Q_a,J] = TIDM_spectral(qn_0,rn_0,q_0,r_0,eta_0,eta_dot_0,a,b,time,Const,Config);
%         F_ad = F0;
        Q_a = Q_a + Const.Dee*Const.q_dot + Const.Kee*Const.q;

        r = [F0;Q_a] - [F_ad;Q_ad];
             
        
        q_np1_k = Const.q;
        q_dot_np1_k = Const.q_dot;
        q_dot_dot_np1_k = Const.q_dot_dot;
        
%         norm(r(7:end));
%     k = k+1;
%     figure(12)
%     plot(k,norm(r(7:end)),'r*')
%     drawnow
    
    end
    
    q(:,it_t+1)         = q_np1_kp1;
    q_dot(:,it_t+1)     = q_dot_np1_kp1;
    q_dot_dot(:,it_t+1) = q_dot_dot_np1_kp1;  
end
