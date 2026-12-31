/** ***************************************************************************
 * @file nano_timer.c
 *
 * @brief nanosic timer file
 *
 * <em>Copyright (C) 2010, Nanosic, Inc.  All rights reserved.</em>
 * Author : Bin.yuan bin.yuan@nanosic.com
 * */

/*
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#include <linux/module.h>
#include <linux/workqueue.h>
#include <linux/jiffies.h>
#include "nano_macro.h"

#define PM_TIMER_TIMEOUT 20000

static struct delayed_work pm_sleep_work;
static bool pm_suspended;

/** ************************************************************************//**
*  @func Nanosic_PM_Sleep
*
*  @brief use to control 803 go to sleep
** */
static void
Nanosic_PM_sleep(void)
{
    /*going to sleep*/
    Nanosic_GPIO_sleep(false);
}

bool Nanosic_PM_is_suspended(void)
{
    return READ_ONCE(pm_suspended);
}

void Nanosic_PM_suspend(void)
{
    WRITE_ONCE(pm_suspended, true);
    cancel_delayed_work_sync(&pm_sleep_work);
}

void Nanosic_PM_resume(void)
{
    WRITE_ONCE(pm_suspended, false);
}

/** ************************************************************************//**
*  @func Nanosic_PM_try_wakeup
*
*  @brief try to control 803 wakeup from lower power mode
** */
void
Nanosic_PM_try_wakeup(void)
{
    int level = 1;
    int retry = 3;

    if(!g_panel_status || READ_ONCE(pm_suspended)) {
        //dbgprint(DEBUG_LEVEL,"8030 is not allowed to wake up under screen off\n");
        return;
    }

    /*get gpio_irq_pin's level , high level present 803 in running state*/
    level = Nanosic_GPIO_irq_level();

    mod_delayed_work(system_freezable_wq, &pm_sleep_work,
                     msecs_to_jiffies(PM_TIMER_TIMEOUT));
    Nanosic_GPIO_sleep(true);
    if(level <= 0){
        dbgprint(ERROR_LEVEL,"waiting for wakeup...\n");
        msleep(25);
        while(retry--) {
            /*try three times*/
            if(Nanosic_GPIO_irq_level() > 0) {
                break;
            }
            /*reset wn8030*/
            if(retry == 0) {
                Nanosic_GPIO_reset();
            }
            /*irq low level duration is 1ms*/
            usleep_range(1000, 1500);
        }
    }
}

/** **************************************************************************
* @func  Nanosic_PM_expire
*
* @brief Handler for delayed sleep work
*
** */
static void Nanosic_PM_expire(struct work_struct *work)
{
    if (READ_ONCE(pm_suspended))
        return;
    dbgprint(INFO_LEVEL,"going to sleep\n");
    /*go to sleep*/
    Nanosic_PM_sleep();
}

/** ************************************************************************//**
*  @func Nanosic_timer_register
*
*  @brief create a delayed sleep work item
*
** */
void Nanosic_PM_init(void)
{
    WRITE_ONCE(pm_suspended, false);
    INIT_DELAYED_WORK(&pm_sleep_work, Nanosic_PM_expire);
    Nanosic_PM_try_wakeup();

    dbgprint(ALERT_LEVEL,"PM module initial\n");
}

/** ************************************************************************//**
 *  @func Nanosic_timer_exit
 *
 *  @brief  destroy the delayed sleep work item
 *
 ** */
void Nanosic_PM_free(void)
{
    WRITE_ONCE(pm_suspended, true);
    cancel_delayed_work_sync(&pm_sleep_work);

    dbgprint(ALERT_LEVEL,"PM module release\n");
}

