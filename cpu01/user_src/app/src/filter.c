#include "IQmathLib.h"
/*
const float cef00[2][6]=
{
{1,   1.9888875905189969,  1,  1,  -1.488054482130496,   0.75362056712502279},      
{1,  -1.9999891989650562,  1,  1,  -1.8477349288896099,  0.89198212197638549}      
};  
const float gain00[2]=
{
0.16514696024512687,                                                   
0.16514696024512687                                       
}; */
/*
const float cef00[2][6]=//椭圆带通 400Hz 1200Hz fs=8000 80 1 4阶
{
1,   1.9967018072638116,  1,  1,  -0.98868836135575999,  0.62237050226617563,
1,  -1.9999785024616978,  1,  1,  -1.7331228688349234 ,  0.82870459366091143
};  
const float gain00[2]=
{
0.26550819282398885,                                                    
0.26550819282398885                                
}; 
*/
const float cef00[2][6]=//椭圆带通 800Hz 1200Hz fs=12000 80 1 4阶 400~1200
{
1,   1.9915945161713828,  1,  1,  -1.4107565113080873,  0.71948738336460993,
1,  -1.9999901764664028,  1,  1,  -1.840378221586275 ,  0.88442292811087342
};  
const float gain00[2]=
{
0.18622149740063054,                                                   
0.18622149740063054                                
}; 
/*
const float cef00[2][6]=//椭圆带通 800Hz 1200Hz fs=12000 80 1 4阶 750~850
{
1,   1.5265208819525511,  1,  1,  -1.7807172987963931,  0.97020863714976979,
1,  -1.9989123222147205,  1,  1,  -1.8210029560355223 ,  0.97315162335087246
};
const float gain00[2]=
{
0.027416082527928248,
0.027416082527928248
};
*/
long cef0[2][6];
long gain0[2];
void InitIIRFilter00(void)
{
long i,j;
for(j=0;j<2;j++)
{
for(i=0;i<6;i++)
{
cef0[j][i]=(long)(cef00[j][i] * 1048576);
}
}
for(i=0;i<2;i++)
{
gain0[i]=(long)(gain00[i] * 1048576);
}
} 
//#pragma CODE_SECTION(IIRFilter00,"RAMCOMM_CMD")
long IIRFilter00(long input)
{
static long out,state[5][3]={0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};
long heng,lie;
for(heng=0;heng<2;heng++)
{
state[heng][0]=/*_IQ20mpy(*/input/*,cef0[heng][3])*/-_IQ20mpy(state[heng][1],cef0[heng][4])-_IQ20mpy(state[heng][2],cef0[heng][5]);
out=/*_IQ20mpy(*/state[heng][0]/*,cef0[heng][0])*/+_IQ20mpy(state[heng][1],cef0[heng][1])+/*_IQ20mpy(*/state[heng][2]/*,cef0[heng][2])*/;
out=_IQ20mpy(out,gain0[heng]);
input=out;
}
for(heng=0;heng<2;heng++)
{
for(lie=2;lie>0;lie--)
{
state[heng][lie]=state[heng][lie-1];
}
}
return out;
} 



/*
const float cefll[2][6]=        //椭圆高通4阶 fs=8000 fc=800  Astop=80dB Apass=1dB
{
1,  -1.9964884704961383,  1,  1,  -0.5915978378489577,  0.28002421769748503,
1,  -1.9800233102699527,  1,  1,  -1.4932956717364609,  0.85062833388426451  
};  
const float gainll[2]=
{
0.41738764546729551,                                                   
0.8401769901679087                                
}; 
*/
/*
const float cefll[2][6]=        //椭圆高通4阶 fs=12000 fc=800  Astop=80dB Apass=1dB
{
1,  -1.9984964723127698,  1,  1,  -1.0147311347815662,  0.39387298975257101,
1,  -1.9914264044917049,  1,  1,  -1.7284732078691754,  0.89413990989894965     
};  
const float gainll[2]=
{
0.53686947092445558,                                                   
0.90759862531636804                               
};*/
const float cefll[2][6]=        //椭圆高通4阶 fs=12000 fc=1000  Astop=80dB Apass=1dB
{
1,  -1.9976112475609267,  1,  1,  -0.79576740490158759,  0.32668992167172006,
1,  -1.9863927357325575,  1,  1,  -1.6178829745615766 ,  0.87146182585614307   
};  
const float gainll[2]=
{
0.47319310616094912,                                                    
0.87531385684619512  
};
long cefl[2][6];
long gainl[2];
void InitIIRFilterll(void)
{
long i,j;
for(j=0;j<2;j++)
{
for(i=0;i<6;i++)
{
cefl[j][i]=(long)(cefll[j][i] * 1048576);
}
}
for(i=0;i<2;i++)
{
gainl[i]=(long)(gainll[i] * 1048576);
}
} 
//#pragma CODE_SECTION(IIRFilterll,"RAMCOMM_CMD")
long IIRFilterll(long input)
{
static long out,state[5][3]={0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};
long heng,lie;
for(heng=0;heng<2;heng++)
{
state[heng][0]=/*_IQ20mpy(*/input/*,cefl[heng][3])*/-_IQ20mpy(state[heng][1],cefl[heng][4])-_IQ20mpy(state[heng][2],cefl[heng][5]);
out=/*_IQ20mpy(*/state[heng][0]/*,cefl[heng][0])*/+_IQ20mpy(state[heng][1],cefl[heng][1])+/*_IQ20mpy(*/state[heng][2]/*,cefl[heng][2])*/;
out=_IQ20mpy(out,gainl[heng]);
input=out;
}
for(heng=0;heng<2;heng++)
{
for(lie=2;lie>0;lie--)
{
state[heng][lie]=state[heng][lie-1];
}
}
return out;
} 

