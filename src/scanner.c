#include "scanner.h"
#include "easing.h"

#define STEPS_PER_SEQUENCE 65
#define DEGREES_PER_STEP   18

typedef enum {
	PAN_FORWARD,
	PAN_REVERSE,
	TILT_FORWARD,
	TILT_REVERSE,
} Step;

static void servo_forward(volatile Servo *servo, TickType_t (*ticker)());
static void servo_reverse(volatile Servo *servo, TickType_t (*ticker)());
static void step(volatile Scanner *scanner, Step step);

Step sequence[STEPS_PER_SEQUENCE] = {
		PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD,
		PAN_FORWARD, PAN_FORWARD, TILT_FORWARD,
		PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE,
		PAN_REVERSE, PAN_REVERSE, TILT_FORWARD,
		PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD,
		PAN_FORWARD, PAN_FORWARD, TILT_FORWARD,
		PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE,
		PAN_REVERSE, PAN_REVERSE, TILT_FORWARD,
		PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD, PAN_FORWARD,
		PAN_FORWARD, PAN_FORWARD, TILT_FORWARD,
		PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE, PAN_REVERSE,
		PAN_REVERSE, PAN_REVERSE
};
volatile Step *next_step = NULL;

// Analyzes the last LDR readings and updates min/max records (if necessary).
void scanner_analyze(volatile Scanner *scanner) {
	LdrQuadReading last_reading = ldrquad_raw_reading(scanner->ldrquad);
	uint16_t avg_reading = ldrquad_avg_reading(&last_reading);
	if (avg_reading < scanner->result.min) {
		scanner->result.min = avg_reading;
		scanner->result.min_pos = (Position) { servo_angle(scanner->pan), servo_angle(scanner->tilt) };
	}
	if (avg_reading > scanner->result.max) {
		scanner->result.max = avg_reading;
		scanner->result.max_pos = (Position) { servo_angle(scanner->pan), servo_angle(scanner->tilt) };
	}
}

// Initializes the scannet.
Scanner scanner_init(volatile LdrQuad *ldrquad, volatile Servo *pan, volatile Servo *tilt, TickType_t (*ticker)()) {
	Scanner scanner = {
			.ldrquad = ldrquad,
			.pan = pan,
			.state = INIT,
	        .ticker = ticker,
			.tilt = tilt,
			.result = (ScanResult) {
				.min = UINT16_MAX,
				.min_pos = { 0, 0 },
				.max = 0,
				.max_pos = { 0, 0 },
			}
	};
	// TODO smooth these out
	servo_rotate(scanner.pan, 0);
	servo_rotate(scanner.tilt, 0);
	return scanner;
}

// Starts the scanner by initializing the sequence and taking the first step.
void scanner_start(volatile Scanner *scanner) {
	scanner->result = (ScanResult) {
		.min = UINT16_MAX,
				.min_pos = { 0, 0 },
				.max = 0,
				.max_pos = { 0, 0 },
	};
	scanner->state = BUSY;
	next_step = sequence;
	scanner_step(scanner);
}

// Executes one step of the scanner sequence.
void scanner_step(volatile Scanner *scanner) {
	if (next_step != NULL) {
		step(scanner, *next_step);
		ldrquad_read(scanner->ldrquad);
		next_step++;
		if (next_step >= &sequence[STEPS_PER_SEQUENCE]) {
			next_step = NULL;
			scanner->state = DONE;
		}
	}
}

// Cancels the execution of the scanner sequence.
void scanner_cancel(volatile Scanner *scanner) {
	next_step = NULL;
	scanner->state = CANCELLED;
}

// Rotates the servos based upon a step.
static void step(volatile Scanner *scanner, Step step) {
	switch (step) {
	case PAN_FORWARD:
		servo_forward(scanner->pan, scanner->ticker);
		break;
	case PAN_REVERSE:
		servo_reverse(scanner->pan, scanner->ticker);
		break;
	case TILT_FORWARD:
		servo_forward(scanner->tilt, scanner->ticker);
		break;
	case TILT_REVERSE:
		servo_reverse(scanner->tilt, scanner->ticker);
		break;
	}
}

// Increases the angle of rotation for a servo.
static void servo_forward(volatile Servo *servo, TickType_t (*ticker)()) {
	//servo_rotate(servo, servo_angle(servo) + DEGREES_PER_STEP);
    servo_ease_to(servo, servo_angle(servo) + DEGREES_PER_STEP, 5000, cubic, ticker);
}

// Decreases the angle of rotation for a servo.
static void servo_reverse(volatile Servo *servo, TickType_t (*ticker)()) {
	//servo_rotate(servo, servo_angle(servo) - DEGREES_PER_STEP);
    servo_ease_to(servo, servo_angle(servo) - DEGREES_PER_STEP, 5000, cubic, ticker);
}
