/**
 * =====================================================================
 * FreeRTOS Kernel Configuration for STM32F401RE Smart Meter
 * =====================================================================
 *
 * @file    FreeRTOSConfig.h
 * @brief   FreeRTOS kernel tuning for STM32 Nucleo F401RE (84 MHz, 96 KB RAM)
 * @version 1.0
 *
 * Memory budget:
 *   Total RAM:  96 KB
 *   Heap:       32 KB (FreeRTOS dynamic allocation)
 *   Stacks:     ~18 KB (5 tasks)
 *   Globals:    ~10 KB (sensor objects, buffers)
 *   Remaining:  ~36 KB (margin)
 * =====================================================================
 */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/* Ensure definitions needed for the STM32 port */
extern uint32_t SystemCoreClock;

/* ==================== Core Configuration ==================== */

#define configUSE_PREEMPTION                     1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION   1
#define configUSE_TICKLESS_IDLE                   0
#define configCPU_CLOCK_HZ                       ( 84000000UL )  /* 84 MHz */
#define configSYSTICK_CLOCK_HZ                   ( configCPU_CLOCK_HZ )
#define configTICK_RATE_HZ                       ((TickType_t)1000)  /* 1 ms tick */
#define configMAX_PRIORITIES                     5   /* Idle(0), Low(1), Normal(2), High(3), Critical(4) */
#define configMINIMAL_STACK_SIZE                 ((uint16_t)128)  /* 128 words = 512 bytes */
#define configMAX_TASK_NAME_LEN                  16
#define configUSE_16_BIT_TICKS                   0   /* 32-bit tick counter */
#define configIDLE_SHOULD_YIELD                  1
#define configUSE_TASK_NOTIFICATIONS             1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES    1

/* ==================== Memory Configuration ==================== */

#define configSUPPORT_STATIC_ALLOCATION          0
#define configSUPPORT_DYNAMIC_ALLOCATION         1
#define configTOTAL_HEAP_SIZE                    ((size_t)(32 * 1024))  /* 32 KB */
#define configAPPLICATION_ALLOCATED_HEAP         0

/* ==================== Synchronization Primitives ==================== */

#define configUSE_MUTEXES                        1
#define configUSE_RECURSIVE_MUTEXES              0
#define configUSE_COUNTING_SEMAPHORES            1
#define configQUEUE_REGISTRY_SIZE                8

/* ==================== Hook Functions ==================== */

#define configUSE_IDLE_HOOK                      1   /* Used for watchdog feeding */
#define configUSE_TICK_HOOK                      0
#define configUSE_MALLOC_FAILED_HOOK             1   /* Trap memory allocation failures */
#define configCHECK_FOR_STACK_OVERFLOW           2   /* Method 2: pattern check (most thorough) */

/* ==================== Runtime Stats & Debugging ==================== */

#define configGENERATE_RUN_TIME_STATS            0
#define configUSE_TRACE_FACILITY                 0
#define configUSE_STATS_FORMATTING_FUNCTIONS     0

/* ==================== Software Timer Configuration ==================== */

#define configUSE_TIMERS                         1
#define configTIMER_TASK_PRIORITY                2   /* Normal priority */
#define configTIMER_QUEUE_LENGTH                 5
#define configTIMER_TASK_STACK_DEPTH             (configMINIMAL_STACK_SIZE * 2)

/* ==================== Co-routine Configuration ==================== */

#define configUSE_CO_ROUTINES                    0
#define configMAX_CO_ROUTINE_PRIORITIES          2

/* ==================== API Include Selection ==================== */

#define INCLUDE_vTaskPrioritySet                 1
#define INCLUDE_uxTaskPriorityGet                1
#define INCLUDE_vTaskDelete                      1
#define INCLUDE_vTaskCleanUpResources            0
#define INCLUDE_vTaskSuspend                     1
#define INCLUDE_vTaskDelayUntil                  1
#define INCLUDE_vTaskDelay                       1
#define INCLUDE_xTaskGetSchedulerState           1
#define INCLUDE_xTimerPendFunctionCall           1
#define INCLUDE_xQueueGetMutexHolder             1
#define INCLUDE_uxTaskGetStackHighWaterMark      1
#define INCLUDE_eTaskGetState                    1

/* ==================== Cortex-M4 Specific ==================== */

/* Interrupt priority configuration for STM32F4
 * STM32 uses 4 priority bits (0-15, lower = higher priority)
 * FreeRTOS needs the lowest priorities for kernel interrupts */

#ifdef __NVIC_PRIO_BITS
    #define configPRIO_BITS     __NVIC_PRIO_BITS
#else
    #define configPRIO_BITS     4   /* STM32F4 uses 4 bits */
#endif

/* Lowest interrupt priority (highest number) for kernel-aware interrupts */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY         15

/* Maximum interrupt priority from which FreeRTOS API calls can be made.
 * Interrupts with priority 0-4 are NOT kernel-aware (for ultra-fast ISRs).
 * Interrupts with priority 5-15 CAN use FreeRTOS API (xSemaphoreGiveFromISR, etc.) */
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY    5

#define configKERNEL_INTERRUPT_PRIORITY          (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY     (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* ==================== Assert Configuration ==================== */

/* configASSERT triggers on failed assertions - helps catch bugs early */
#define configASSERT( x ) if( ( x ) == 0 ) { taskDISABLE_INTERRUPTS(); for( ;; ); }

/* ==================== STM32 Handler Mappings ==================== */

/* Map FreeRTOS interrupt handlers to STM32 HAL names */
#define vPortSVCHandler     SVC_Handler
#define xPortPendSVHandler  PendSV_Handler
#define xPortSysTickHandler SysTick_Handler

#endif /* FREERTOS_CONFIG_H */
