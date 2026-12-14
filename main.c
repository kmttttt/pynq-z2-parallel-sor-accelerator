
#include <stdint.h>
#include <stdbool.h>

#include "xil_io.h"
#include "xil_printf.h"
#include "sleep.h"
#include "xiltimer.h"
#include "xparameters.h"

/* AXI GPIO base addresses */
#define GPIO0_BASE  0x41200000U
#define GPIO1_BASE  0x41210000U
#define GPIO2_BASE  0x41220000U

#ifndef XPAR_AXI_GPIO_3_BASEADDR
#error "AXI GPIO 3 missing. Update Vitis platform from the latest XSA."
#endif

#define GPIO3_BASE XPAR_AXI_GPIO_3_BASEADDR

/* AXI GPIO register offsets */
#define GPIO_DATA   0x00U
#define GPIO_TRI    0x04U
#define GPIO2_DATA  0x08U
#define GPIO2_TRI   0x0CU

#define N 8

#define Q_ONE       65536
#define Q_EIGHT     524288
#define Q_INV8      8192

#define STATUS_BUSY     (1U << 0)
#define STATUS_DONE     (1U << 1)
#define STATUS_OVERFLOW (1U << 2)

#define MAX_ERROR 328U

/* Must match the actual PS FCLK_CLK0 frequency. */
#define PL_CLOCK_HZ 50000000ULL


/* =====================================================
   TIMER UTILITIES
===================================================== */

static uint32_t xtime_elapsed_us(XTime start, XTime end)
{
    uint64_t elapsed_ticks = (uint64_t)(end - start);
    uint64_t counts_per_second =
        (uint64_t)COUNTS_PER_SECOND;

    if (counts_per_second == 0ULL)
        return 0U;

    uint64_t whole_seconds =
        elapsed_ticks / counts_per_second;

    uint64_t remaining_ticks =
        elapsed_ticks % counts_per_second;

    uint64_t elapsed_us =
        whole_seconds * 1000000ULL +
        (remaining_ticks * 1000000ULL) / counts_per_second;

    if (elapsed_us > 0xFFFFFFFFULL)
        return 0xFFFFFFFFU;

    return (uint32_t)elapsed_us;
}


static void print_elapsed_time(
    const char *label,
    uint32_t elapsed_us)
{
    xil_printf("%s: %u.%03u ms (%u us)\r\n",
               label,
               (unsigned int)(elapsed_us / 1000U),
               (unsigned int)(elapsed_us % 1000U),
               (unsigned int)elapsed_us);
}


/* Print uint64_t without relying on xil_printf %llu support. */
static void print_u64_decimal(
    const char *label,
    uint64_t value)
{
    char digits[21];
    unsigned int pos = sizeof(digits);

    digits[--pos] = '\0';

    do {
        digits[--pos] =
            (char)('0' + (value % 10ULL));

        value /= 10ULL;

    } while (value != 0ULL && pos > 0U);

    xil_printf("%s%s\r\n", label, &digits[pos]);
}


/* =====================================================
   Q16.16 ARITHMETIC
   Matches signed Verilog arithmetic right shift.
===================================================== */

static int64_t asr64(
    int64_t value,
    unsigned int shift)
{
    const int64_t divisor =
        (int64_t)1 << shift;

    if (value >= 0)
        return value / divisor;

    return -(((-value) + divisor - 1) / divisor);
}


static bool fit_int32(
    int64_t value,
    int32_t *output)
{
    if (value < (-2147483647LL - 1LL) ||
        value > 2147483647LL)
        return false;

    *output = (int32_t)value;
    return true;
}


/* =====================================================
   ARM SOFTWARE SOR REFERENCE
===================================================== */

static int sor_reference(
    int32_t output[8],
    uint32_t *iterations,
    uint32_t *converged)
{
    const int32_t tolerance = 65;
    const int max_iterations = 1000;

    int32_t x[N] = {0};
    int32_t b[N];
    int32_t invD[N];

    int i, j, iteration;

    *iterations = 0U;
    *converged = 0U;

    /* Initialize the same test problem as the Verilog TB. */
    for (i = 0; i < N; ++i) {
        b[i] = (i % 4 + 1) * Q_ONE;
        invD[i] = Q_INV8;
        x[i] = 0;
    }

    for (iteration = 0;
         iteration < max_iterations;
         ++iteration) {

        bool iteration_ok = true;

        for (i = 0; i < N; ++i) {

            int64_t sum_q32 = 0;

            /* A[i][j] = 1 for j != i. */
            for (j = 0; j < N; ++j) {
                if (j != i)
                    sum_q32 +=
                        (int64_t)Q_ONE * x[j];
            }

            int32_t sum_q16;
            int32_t rhs_q16;
            int32_t x_star;
            int32_t x_new;

            if (!fit_int32(
                    asr64(sum_q32, 16),
                    &sum_q16))
                return -1;

            int64_t rhs =
                (int64_t)b[i] - sum_q16;

            if (!fit_int32(rhs, &rhs_q16))
                return -1;

            /* Multiply by inverse diagonal. */
            int64_t product =
                (int64_t)rhs_q16 * invD[i];

            if (!fit_int32(
                    asr64(product, 16),
                    &x_star))
                return -1;

            /* SOR omega = 1.25. */
            int64_t diff =
                (int64_t)x_star - x[i];

            int64_t omega_diff =
                diff + asr64(diff, 2);

            if (!fit_int32(
                    (int64_t)x[i] + omega_diff,
                    &x_new))
                return -1;

            /* In-place SOR update. */
            x[i] = x_new;

            uint64_t abs_update =
                (uint64_t)(omega_diff < 0
                    ? -omega_diff : omega_diff);

            if (abs_update > (uint64_t)tolerance)
                iteration_ok = false;
        }

        *iterations = (uint32_t)(iteration + 1);

        if (iteration_ok) {
            *converged = 1U;
            break;
        }
    }

    for (i = 0; i < N; ++i)
        output[i] = x[i];

    return 0;
}


/* =====================================================
   PRINT Q16.16 VALUES
===================================================== */

static void print_q16(
    const char *label,
    unsigned int index,
    int32_t raw)
{
    uint64_t magnitude =
        raw < 0
            ? (uint64_t)(-(int64_t)raw)
            : (uint64_t)raw;

    uint32_t whole =
        (uint32_t)(magnitude >> 16);

    uint32_t fraction =
        (uint32_t)(
            (((magnitude & 0xFFFFULL) * 1000ULL)
             + 32768ULL) / 65536ULL);

    if (fraction == 1000U) {
        whole++;
        fraction = 0U;
    }

    xil_printf(
        "%s[%u] = %s%u.%03u raw=0x%x\r\n",
        label,
        index,
        raw < 0 ? "-" : "",
        (unsigned int)whole,
        (unsigned int)fraction,
        (unsigned int)(uint32_t)raw
    );
}


/* =====================================================
   CONTROL BUS

   bit 0     = start
   bit 1     = cfg_we
   bits 11:2 = x_rd_index
===================================================== */

static void set_control(
    uint32_t start,
    uint32_t cfg_we,
    uint32_t index)
{
    uint32_t value =
          (start & 1U)
        | ((cfg_we & 1U) << 1)
        | ((index & 0x3FFU) << 2);

    Xil_Out32(GPIO1_BASE + GPIO_DATA, value);
}


/* =====================================================
   GPIO INITIALIZATION
===================================================== */

static void gpio_init(void)
{
    /* GPIO0: both channels output. */
    Xil_Out32(GPIO0_BASE + GPIO_TRI, 0x00000000U);
    Xil_Out32(GPIO0_BASE + GPIO2_TRI, 0x00000000U);

    /* GPIO1: channel 1 output, channel 2 input. */
    Xil_Out32(GPIO1_BASE + GPIO_TRI, 0x00000000U);
    Xil_Out32(GPIO1_BASE + GPIO2_TRI, 0xFFFFFFFFU);

    /* GPIO2: status input. */
    Xil_Out32(GPIO2_BASE + GPIO_TRI, 0xFFFFFFFFU);

    /* GPIO3: cycle counter input on channel 1. */
    Xil_Out32(GPIO3_BASE + GPIO_TRI, 0xFFFFFFFFU);

    Xil_Out32(GPIO0_BASE + GPIO_DATA, 0U);
    Xil_Out32(GPIO0_BASE + GPIO2_DATA, 0U);

    set_control(0U, 0U, 0U);
}


/* =====================================================
   WRITE ONE CONFIGURATION WORD

   cfg_addr is a WORD address, not byte address.
===================================================== */

static void write_word(
    uint32_t address,
    uint32_t value)
{
    Xil_Out32(GPIO0_BASE + GPIO2_DATA, address);
    Xil_Out32(GPIO0_BASE + GPIO_DATA, value);

    /* Pulse cfg_we. */
    set_control(0U, 1U, 0U);
    set_control(0U, 0U, 0U);
}


/* =====================================================
   LOAD MATRIX AND VECTORS INTO FPGA
===================================================== */

static void load_problem(void)
{
    unsigned int i, j;

    xil_printf("Loading matrix A...\r\n");

    for (i = 0; i < N; ++i) {
        for (j = 0; j < N; ++j) {

            uint32_t value =
                (i == j) ? Q_EIGHT : Q_ONE;

            write_word(i * N + j, value);
        }
    }

    xil_printf("Loading vector b...\r\n");

    for (i = 0; i < N; ++i)
        write_word(64U + i, (i % 4U + 1U) * Q_ONE);

    xil_printf("Loading initial x...\r\n");

    for (i = 0; i < N; ++i)
        write_word(72U + i, 0U);

    xil_printf("Loading inverse diagonal...\r\n");

    for (i = 0; i < N; ++i)
        write_word(80U + i, Q_INV8);
}


/* =====================================================
   MAIN APPLICATION
===================================================== */

int main(void)
{
    int32_t arm_x[N];
    int32_t fpga_x[N];

    uint32_t arm_iterations = 0U;
    uint32_t arm_converged = 0U;

    uint32_t status = 0U;
    uint32_t timeout = 0U;
    uint32_t i;

    uint32_t maximum_error = 0U;
    bool pass = true;

    /* Cortex-A9 timer variables. */
    XTime arm_start, arm_end;
    XTime fpga_start, fpga_end;

    uint32_t arm_elapsed_us = 0U;
    uint32_t fpga_observed_us = 0U;

    /* PL hardware cycle counter. */
    uint32_t hardware_cycles = 0U;
    uint64_t hardware_time_ns = 0ULL;

    xil_printf("\r\n");
    xil_printf("====================================\r\n");
    xil_printf(" ELL305 SOR ACCELERATOR\r\n");
    xil_printf(" ARM SOFTWARE REFERENCE + FPGA RTL\r\n");
    xil_printf("====================================\r\n");


    /* PART 1: Run and measure ARM reference. */

    xil_printf("\r\nRunning ARM reference...\r\n");

    XTime_GetTime(&arm_start);

    if (sor_reference(
            arm_x,
            &arm_iterations,
            &arm_converged) != 0) {

        xil_printf("ERROR: ARM reference failed.\r\n");
        return -1;
    }

    XTime_GetTime(&arm_end);

    arm_elapsed_us =
        xtime_elapsed_us(arm_start, arm_end);

    print_elapsed_time(
        "ARM SOR compute time",
        arm_elapsed_us
    );

    xil_printf("ARM iterations: %u\r\n",
               (unsigned int)arm_iterations);

    xil_printf("ARM converged: %u\r\n",
               (unsigned int)arm_converged);

    for (i = 0; i < N; ++i)
        print_q16("ARM x", i, arm_x[i]);

    if (!arm_converged) {
        xil_printf("ERROR: ARM did not converge.\r\n");
        return -1;
    }


    /* PART 2: Initialize GPIO. */

    xil_printf("\r\nInitializing AXI GPIO...\r\n");

    gpio_init();


    /* PART 3: Load FPGA memories. */

    xil_printf("Loading FPGA problem...\r\n");

    load_problem();

    xil_printf("FPGA configuration complete.\r\n");


    /* PART 4: Start FPGA and measure PS-observed latency. */

    xil_printf("\r\nStarting FPGA...\r\n");
    xil_printf("Waiting for DONE...\r\n");

    /* UART printing is deliberately outside this interval. */
    XTime_GetTime(&fpga_start);

    set_control(1U, 0U, 0U);

    /* Clear start. */
    set_control(0U, 0U, 0U);


    /* PART 5: Poll FPGA status until completion. */

    timeout = 0U;

    while (timeout < 10000000U) {

        status = Xil_In32(GPIO2_BASE + GPIO_DATA);

        if (status & STATUS_OVERFLOW) {
            xil_printf("ERROR: FPGA overflow!\r\n");
            return -1;
        }

        if (status & STATUS_DONE)
            break;

        timeout++;
    }

    if (!(status & STATUS_DONE)) {

        xil_printf("ERROR: FPGA timeout!\r\n");

        xil_printf("Status = 0x%x\r\n",
                   (unsigned int)status);

        return -1;
    }

    XTime_GetTime(&fpga_end);

    fpga_observed_us =
        xtime_elapsed_us(fpga_start, fpga_end);

    print_elapsed_time(
        "PS-observed FPGA start-to-DONE latency",
        fpga_observed_us
    );

    xil_printf("FPGA DONE received!\r\n");


    /* PART 6: Read final PL hardware cycle counter. */

    hardware_cycles =
        Xil_In32(GPIO3_BASE + GPIO_DATA);

    hardware_time_ns =
        ((uint64_t)hardware_cycles * 1000000000ULL
         + (PL_CLOCK_HZ / 2ULL))
        / PL_CLOCK_HZ;

    xil_printf("\r\n--- HARDWARE CYCLE COUNTER ---\r\n");

    xil_printf("Cycle counter AXI GPIO base: 0x%x\r\n",
               (unsigned int)GPIO3_BASE);

    xil_printf("PL clock assumed: 50 MHz\r\n");

    xil_printf("Exact Hardware Cycles: %u\r\n",
               (unsigned int)hardware_cycles);

    print_u64_decimal(
        "Calculated PL compute time: ",
        hardware_time_ns
    );

    xil_printf("(nanoseconds)\r\n");

    if (hardware_cycles == 0U) {
        xil_printf(
            "WARNING: Counter read zero. "
            "Verify counter latch and GPIO3 wiring.\r\n"
        );
    }

    xil_printf("------------------------------\r\n");


    /* PART 7: Read FPGA solution. */

    xil_printf("\r\nReading FPGA solution...\r\n");

    for (i = 0; i < N; ++i) {

        set_control(0U, 0U, i);

        /* Wait for synchronous RAM read. */
        usleep(10U);

        fpga_x[i] =
            (int32_t)Xil_In32(
                GPIO1_BASE + GPIO2_DATA
            );

        print_q16("FPGA x", i, fpga_x[i]);
    }

    set_control(0U, 0U, 0U);


    /* PART 8: Compare ARM and FPGA solutions. */

    xil_printf("\r\nComparing ARM and FPGA...\r\n");

    for (i = 0; i < N; ++i) {

        int64_t diff =
            (int64_t)fpga_x[i] - (int64_t)arm_x[i];

        uint32_t error =
            (uint32_t)(diff < 0 ? -diff : diff);

        xil_printf(
            "x[%u] error = %u raw units\r\n",
            i,
            (unsigned int)error
        );

        if (error > maximum_error)
            maximum_error = error;

        if (error > MAX_ERROR)
            pass = false;
    }

    xil_printf("\r\n====================================\r\n");

    xil_printf("Maximum error = %u\r\n",
               (unsigned int)maximum_error);

    if (pass)
        xil_printf("PASS: ARM AND FPGA MATCH!\r\n");
    else
        xil_printf("FAIL: RESULTS DO NOT MATCH!\r\n");

    xil_printf("====================================\r\n");

    while (1) {
        /* Keep application alive for inspection. */
    }

    return 0;
}
