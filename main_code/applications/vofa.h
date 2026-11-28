#ifndef _VOFA_H
#define _VOFA_H

#define CH_COUNT 6
struct Frame
{
	float fdata[CH_COUNT];
	unsigned char tail[4];
};



void Send_vofa_4(float data_1,float data_2,float data_3,float data_4);
void Send_vofa_2(float data_1,float data_2);
void Send_vofa_6(float data_1,float data_2,float data_3,float data_4,float data_5,float data_6);


#endif
