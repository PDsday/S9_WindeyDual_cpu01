#ifndef	_SpiFlash_
#define	_SpiFlash_


/***************************************************************************************************************/

#define	SPIFRAMELEN	15				//SPI 帧长度


struct	FLASHSTATUSREG_BIT{
unsigned int rsvd1:8;			//BIT15~8保留
unsigned int WPEN:1;			//BIT7	Write Protect Enable
unsigned int rsvd2:3;			//BIT6~4保留
unsigned int BP:2;				//BIT3~2 Block Protect 0 None   1 0C00-0FFF 2 800-0FFF 3 0000-0FFF	
unsigned int WEL:1;				//BIT1	Write Enable 0 写不允许   1 写允许	 The WEL bit can only be set by the WREN instruction and can be reset by the WRDI instruction.
unsigned int RDY:1;				//BIT0	读写标志 0 ready   1 a write cycle is in progress	//(Ready) bit indicates whether the CAT25320 is busy with a write operation.
};
union	FLASHSTATUSREG{
unsigned int all;
struct	FLASHSTATUSREG_BIT	bit;
};

#define	 WREN_OPCODE  	6	//Enable Write Operations	0000  0110B
#define	 WRDI_OPCODE 	4	//Disable Write Operations	0000  0100B
#define	 RDSR_OPCODE 	5	//Read Status Register		0000  0101B 
#define	 WRSR_OPCODE 	1	//Write Status Register		0000  0001B 
#define	 READ_OPCODE 	3	//Read Data from Memory		0000  0011B 
#define	 WRITE_OPCODE	2	// Write Data to Memory		0000  0010B 


//eeprom (MB85RS64PNF 铁电存储器 8k*8 bit spi)
#define  FLASH_SYS_PARA_START_ADDR        0       //
#define  FLASH_SYS_PARA_CRC_ADDR          0x07fa  //crc
//#define  FLASH_SYS_PARA_VER_ADDR          0x07fc  //Version
#define  FLASH_SYS_PARA_FLAG_ADDR         0x07fe  //
#define  FLASH_SYS_BAK_START_ADDR         0x0800  //
#define  FLASH_SYS_BAK_CRC_ADDR           0x0ffa  //crc
//#define  FLASH_SYS_BAK_VER_ADDR           0x0ffc  //Version
#define  FLASH_SYS_BAK_FLAG_ADDR          0x0ffe  //

/*
#define	 FLASH_MOTOR_PARA_START_ADDR		0		//
#define  FLASH_MOTOR_PARA_CRC_ADDR          0x07fa  //crc
#define  FLASH_MOTOR_PARA_VER_ADDR          0x07fc  //Version
#define	 FLASH_MOTOR_PARA_FLAG_ADDR		    0x07fe	//
#define	 FLASH_MOTOR_BAK_START_ADDR		    0x0800	//
#define  FLASH_MOTOR_BAK_CRC_ADDR           0x0ffa  //crc
#define  FLASH_MOTOR_BAK_VER_ADDR           0x0ffc  //Version
#define	 FLASH_MOTOR_BAK_FLAG_ADDR		    0x0ffe	//
*/
//#define  MOTOR_POS_ADDR             0x07fc - 12  //(long pos + crc16 = 6  ) + bak = 12
#define  MOTOR_POS_ADDR             0x1800  //(0xaa + id + long pos + crc16 = 8  ) + bak = 16       id  0：旧数据       0x55：新数据
#define  MOTOR_POS_REC_SIZE         16  //1条记录占用空间(byte)
#define  MOTOR_POS_REC_MAXNUM       16  //最大16条记录（空间 = 16 * 16 = 256byte  循环记录）

#define  ALARM_POSLOS_ADDR          (MOTOR_POS_ADDR +  MOTOR_POS_REC_SIZE * MOTOR_POS_REC_MAXNUM) //编码器故障  (0xaa55 + 0xF8E5(Crc))

#define  ALARM_DSPRST_ADDR          (ALARM_POSLOS_ADDR +  4) //看门狗复位故障  (0xaa55 + 0xF8E5(Crc))

struct  FlashParaFomat{
    unsigned int ID;
    unsigned int Data;
};

//#define MOTRO_PARA_VER  3   //注：修改电机参数结构体或默认参数时必须更改版本号，确保程序更新时可以自动将默认参数写入eerom中！！！

struct  MotorCtrlPara{      //注：修改电机参数结构体或默认参数时必须更改版本号，确保程序更新时可以自动将默认参数写入eerom中！！！
    unsigned int R;     /*定子电阻*/
    unsigned int Phi;   /*永磁磁链*/
    unsigned int Ld;    /*d轴电感*/
    unsigned int Lq;    /*q轴电感*/
    unsigned int PP_num;/*电机极对数*/
    unsigned int PI_p;  /*电流环比例*/
    unsigned int PI_i;  /*电流环积分*/
    unsigned int Sensor;/*温度传感器类型 0:kty84 1:pt100*/
    unsigned int Rate_I;/*电机额定电流 0.1A*/
    unsigned int Angle; /*电机初始偏角*/
    unsigned int BkOnDelay; /*电机制动器开延时*/
    unsigned int BkOffDelay; /*电机制动器关延时*/
};

//电机1 菲仕10.6KW(电机暂无，待定，暂用电机3的参数)
#define MOTOR_DEFAULT_PARA1 {\
115,\
276,\
2,\
2,\
3,\
10000,\
500,\
0,\
300,\
186,\
320,\
356,\
}

//电机2 菲仕13.4KW(U31012A303-210)ok
#define MOTOR_DEFAULT_PARA2 {\
55,\
213,\
2,\
2,\
4,\
10000,\
500,\
0,\
376,\
186,\
320,\
356,\
}

//电机3 Windey10.6KW   (YDPM-106-30)ok
#define MOTOR_DEFAULT_PARA3 {\
115,\
276,\
2,\
2,\
3,\
10000,\
500,\
0,\
300,\
186,\
320,\
356,\
}
//电机4 Windey13.4KW(YDPM-134-30  FSPM-134-30/1  运达和phase使用相同的参数:用phase  )ok
#define MOTOR_DEFAULT_PARA4 {\
115,\
308,\
3,\
3,\
3,\
10000,\
500,\
0,\
380,\
186,\
320,\
356,\
}
//注:无电机5
//电机6 18.7KW(YDPM-187-20/1  FSPM-187-20  扉页和phase使用相同的参数:用phase  )ok  (ld测试结果为3，实际采用2)
#define MOTOR_DEFAULT_PARA6 {\
91,\
305,\
2,\
2,\
3,\
10000,\
500,\
0,\
520,\
186,\
450,\
356,\
}

extern unsigned int Spi_Oprate_Flag;//0: 操作FLASH     1: 操作W5500
extern int  FlashMotorPosInit;  //使用保存的电机位置的最新记录初始化当前位置
extern unsigned int  ToSaveFlag;  //是否需要保存，=0xA151时有更改 =0x51A1需要保存
extern long FlashInitPos;       //从flash中取出的桨叶角度

#endif

