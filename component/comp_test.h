/**
 * @file comp_test.h
 * @brief 临时台架测试旁路开关（默认全部关闭）。
 *
 * 仅供台架单模块测试：打开对应开关后，摩擦轮/拨盘就绪联锁不再生效。
 * 正式上场前必须把下面所有宏改回 0 并重新编译烧录全部板卡，否则会跳过
 * 摩擦轮就绪等安全联锁。所有旁路都不绕过 armed 与 CAN3 链路。
 */
#pragma once

/* 主板：发射模式生成不再要求摩擦轮 ready（仅用于只测拨盘的台架）。
 * 打开后拨盘可能在摩擦轮未转/未接时供弹，务必确认台架无弹。 */
#define COMP_TEST_BYPASS_MAIN_FRICTION_READY 0

/* 从板：拨盘不再要求主板 FRICTION_READY 标志（仍需 armed、CAN3 链路、拨盘在线）；
 * 仅用于只测拨盘的台架，可能在没有摩擦轮时供弹。 */
#define COMP_TEST_BYPASS_SLAVE_DIAL_FRICTION 0
