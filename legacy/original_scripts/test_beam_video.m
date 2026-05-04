framesPath = 'D:\1-Projects\IMT projects\Garden pipe\code from Vincent\0-damping-full_model-Dyn_Essai_release_Beam_Andrea-6.3\data_of_end_tip\data_of_paper_u8\Figure\U8_ini4_XZ_damping\';%ͼ����������·����ͬʱҪ��֤ͼ���С��ͬ
videoName = 'U_8_ini4_XZ_damping.avi';%��Ƶ�ļ�������
fps = 100; %֡��
startFrame = 1; %��ʼ
endFrame = 2000; %����
U_8_ini4_XZ_damping.Quality = 50;
if(exist('videoName','file'))
    delete videoName.avi
end
 
aviobj=VideoWriter(videoName,'Uncompressed AVI'); 
aviobj.FrameRate=fps;
 
open(aviobj);

for i=startFrame:endFrame
    fileName=sprintf('%.3f',0.005*i); 
    frames=imread([framesPath,fileName,'.png']);
    writeVideo(aviobj,frames);
end
close(aviobj);
