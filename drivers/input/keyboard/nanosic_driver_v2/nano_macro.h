/** ***************************************************************************
 * @file nano_macro.h
 *
 */
#ifndef _NANO_MACRO_H_
#define _NANO_MACRO_H_

#include <linux/device.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/version.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/timer.h>

/*SDK版本号*/
#define DRV_VERSION  "1.3.3"

#define DRV_TOKEN    "nanodev"

#define DEBUG_LEVEL	            (7)
#define INFO_LEVEL	            (5)
#define ERROR_LEVEL	            (3)
#define ALERT_LEVEL	            (1)

/*设备挂载的i2c bus id*/
#define I2C_BUS_ID              (2)

/*设备的i2c addr*/
#define I2C_SLAVE_ADDR          (0x4c)  /*high 7bits   从设备地址，第一个字节的高7位，后一位是读写位*/

/*默认写的i2c长度是66bytes*/
#define I2C_DATA_LENGTH_WRITE   (66)

/*默认读的i2c长度是67bytes*/
#define I2C_DATA_LENGTH_READ    (68)

/*I2C GPIO中断线的中断编号 , 需要依据平台重新设置*/
#define I2C_GPIO_IRQNO          (60)

#define FIELD_HOST              (0x80)
#define FIELD_803X              (0x18)
#define FIELD_176X              (0x38)

/*input设备结构体*/
struct nano_input_create_dev {
	__u8 name[128];
	__u8 phys[64];
	__u8 uniq[64];
	__u8 *rd_data;
	__u16 rd_size;
	__u16 bus;
	__u32 vendor;
	__u32 product;
	__u32 version;
	__u32 country;
} __attribute__((__packed__));

typedef int (*handler_expired)(void);
//typedef int (*handler_tasklet)(void);
typedef int (*handler_workqueue)(void* data);

/*worker 结构体信息*/
struct nano_worker_client{
    struct work_struct worker;
    struct workqueue_struct* worker_queue;
    struct delayed_work worker_delay;
    handler_workqueue worker_func;
    void * worker_data;
    atomic_t schedule_count;
    atomic_t schedule_delay_count;
};

/*i2c 设备信息*/
struct nano_i2c_client{
    handler_workqueue func; 	/*i2c read function*/
    atomic_t i2c_read_count;  	/*i2c读次数*/
    atomic_t i2c_error_count; 	/*错误包数*/
    struct i2c_adapter *adapter;
    int  i2c_bus_id;        	/*I2C bus id*/
    int  i2c_slave_addr;    	/*I2C slave device address*/
    int  irqno;
    int  irqflags;
    struct nano_worker_client* worker;
    struct mutex read_mutex;
    struct mutex write_mutex;
    struct device *dev;
    struct input_dev *input_dev;
    spinlock_t input_report_lock;
};

/*input数据包类型*/
typedef enum{
    EM_PACKET_KEYBOARD = 0, /*键盘*/
    EM_PACKET_CONSUMER,    /*多媒体*/
    EM_PACKET_MOUSE,        /*鼠标*/
    EM_PACKET_TOUCH,        /*触摸*/
    EM_PACKET_VENDOR,       /*vendor*/
    EM_PACKET_UNKOWN,       /*未知*/
}EM_PacketType;;

/*screen status*/
typedef enum {
    SCREEN_OFF,
    SCREEN_ON,
}Screen_StatusType;

#define SCREEN_DATA_LENGTH (9)
#define SCREEN_STATUS_OFFSET (8)

/*
 * Logging and Debugging
 */
    /* The main debug macro.  Uncomment to enable debug messages */
#define DEBUG

    /* Make sure we have a per-module token */
#ifndef DRV_TOKEN
#error Module must #define DRV_TOKEN to be a short nickname of the module.
#endif
    /* Error messages -- always sent to log */
#undef errprint
#undef errmsg
#define errprint(__format_and_args...) \
    printk(DRV_TOKEN ": ERROR: " __format_and_args)

#define errmsg(__msg...) errprint(DRV_TOKEN,##__msg)

//module_param(debug,int,S_IRUSR|S_IWUSR|S_IWGRP|S_IRGRP);
//MODULE_PARM_DESC(debug, "Set internal debugging level, higher is more verbose");

/*设置默认打印级别*/
extern int debuglevel;

#undef dbgprint
#undef dbgmsg
#define dbgprint(__level, __format, __args...) \
do { \
    if ((int)debuglevel >= (int)__level) { \
        if ((int)__level <= ERROR_LEVEL) \
            pr_err(DRV_TOKEN ": " __format, ##__args); \
        else if ((int)__level <= INFO_LEVEL) \
            pr_info(DRV_TOKEN ": " __format, ##__args); \
        else \
            pr_debug(DRV_TOKEN ": " __format, ##__args); \
    } \
} while (0)

#ifdef DEBUG
    /**
     * @brief Send a debug message to the log facility.
     * @ingroup albrxdoc_util
     * @details This macro sends a message to the logging facility with a
     * simple token prefix.  This message is delivered iff the __level
     * parameter is not greater than the value of the \c debug static variable.
     * @note If \c DEBUG is undefined (i.e. the \#define is not active), no
     * debug messages are sent to the logging facility, regardless of level.
     */
#define dbgmsg(__level,__msg...) dbgprint(__level,DRV_TOKEN,##__msg)
#else /* !DEBUG */
#define dbgmsg(__level,__msg...)
#endif
    /* Assertions -- only checked if DEBUG is defined */
#undef ASSERT
#ifdef DEBUG
#define ASSERT(__condition,__fail_action) \
    do { \
        if (!(__condition)) { \
            errmsg("ASSERT(%s:%d): %s\n",__FILE__,__LINE__,#__condition); \
            __fail_action ; \
        } \
    } while (0)
#else
#define ASSERT(__c,__f)
#endif

extern struct nano_i2c_client* gI2c_client;

/*打印raw data数组*/
static inline void rawdata_show(const char* descp,char* buf , size_t size)
{
	int i=0;
	char display[300]={0};

    if (!descp)
        return;

    strcat(display, "[[[");
	for (i = 0; i < (size>15?15:size); i++){
		char  str[4]={0};
		snprintf(str,sizeof(str),"%02X",buf[i]);
		strcat(display,str);
	}
	strcat(display,"]]]");

	dbgprint(INFO_LEVEL,"%s -> %s\n",descp,display);
}

extern int  Nanosic_chardev_register(void);
extern void Nanosic_chardev_release(void);
extern int  Nanosic_chardev_client_write(char* data, size_t datalen);
extern int  Nanosic_chardev_client_notify_close(void);
extern void Nanosic_timer_register(struct nano_i2c_client* i2c_client);
extern void Nanosic_timer_release(void);
extern void Nanosic_sysfs_create(struct device* dev);
extern void Nanosic_sysfs_release(struct device* dev);
extern struct nano_worker_client*
            Nanosic_workQueue_register(struct nano_i2c_client* i2c_client);
extern void Nanosic_workQueue_release(struct nano_worker_client* worker_client);
extern void Nanosic_workQueue_schedule(struct nano_worker_client* worker_client);
extern int  Nanosic_i2c_read(struct nano_i2c_client* i2c_client,void *buf, size_t len);
extern int  Nanosic_i2c_write(struct nano_i2c_client* i2c_client,void *buf, size_t len);
extern int  Nanosic_i2c_parse(char* data, size_t datalen);
extern int  Nanosic_i2c_read_handler(void* data);
extern struct nano_i2c_client*
            Nanosic_i2c_register(struct i2c_client *client, int irqno, u32 irq_flags);
extern void Nanosic_i2c_release(struct nano_i2c_client* i2c_client);
extern int  Nanosic_i2c_read_version(struct i2c_client *client);
extern irqreturn_t
            Nanosic_i2c_irq(int irq, void *dev_id);
extern int  Nanosic_input_register(void);
extern int  Nanosic_input_release(void);
extern int  Nanosic_input_write(EM_PacketType type ,void *buf, size_t len);
extern int  Nanosic_GPIO_recovery(struct nano_i2c_client* client , char* data, int datalen);
extern int  Nanosic_GPIO_register(struct device *dev);
extern int  Nanosic_Hall_notify(void);
extern int  Nanosic_RequestGensor_notify(void);
extern void Nanosic_GPIO_release(void);
extern void Nanosic_GPIO_sleep(bool sleep);
extern int  Nanosic_GPIO_irqno(void);
extern int  Nanosic_GPIO_irq_level(void);
extern void Nanosic_GPIO_reset(void);
extern void Nanosic_GPIO_set(int gpio_pin,bool gpio_level);
extern void Nanosic_cache_expire(struct timer_list *t);
extern int  Nanosic_cache_insert(EM_PacketType type ,void *data, size_t datalen);
extern int  Nanosic_cache_init(void);
extern int  Nanosic_cache_release(void);
extern int  Nanosic_cache_put(void);
extern void Nanosic_PM_init(void);
extern void Nanosic_PM_free(void);
extern void Nanosic_PM_try_wakeup(void);
extern void Nanosic_PM_suspend(void);
extern void Nanosic_PM_resume(void);
extern bool Nanosic_PM_is_suspended(void);

extern char gVers803x[21];
extern char gVers176x[21];
extern short gHallStatus;
extern bool g_panel_status;
extern int g_wakeup_irqno;

#define STREAM_TO_UINT8(u8, p)   {u8 = (unsigned char)(*(p)); (p) += 1;}
#define STREAM_TO_UINT16(u16, p) {u16 = ((unsigned short)(*(p)) + (((unsigned short)(*((p) + 1))) << 8)); (p) += 2;}

#endif /* _NANO_MACRO_H_ */

