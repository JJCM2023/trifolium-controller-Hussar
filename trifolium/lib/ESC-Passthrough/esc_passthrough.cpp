#include <Arduino.h>

#include "4Way.h" // 4way process
#include "ESC_Serial.h"
#include "Global.h" // globale variablen
#include "MSP.h" // MSP process
#include "elapsedMillis.h"
#include "esc_passthrough.h" // Header
#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "onewire_receive.pio.h"
#include "onewire_transmit.pio.h"
#include "pico/stdlib.h"

uint16_t serial_rx_counter = 0;
uint16_t serial_tx_counter = 0;
uint16_t serial_buffer_len = 0;

bool wasConnected = false;

bool serial_command = false;

bool passthroughSetup = false;

uint8_t passthroughPins[8] = {255, 255, 255, 255, 255, 255, 255, 255};
uint8_t escCount = 0;
uint32_t clockFreq = 0;

gpio_function_t externalPinFunctions[8] = {GPIO_FUNC_NULL, GPIO_FUNC_NULL, GPIO_FUNC_NULL, GPIO_FUNC_NULL, GPIO_FUNC_NULL, GPIO_FUNC_NULL, GPIO_FUNC_NULL, GPIO_FUNC_NULL};

void beginPassthrough(uint8_t *pins, uint8_t pinCount, PIO pio, int8_t sm) {
	if (passthroughSetup) {
		return;
	}
	//Serial.begin(115200);
	Serial.ignoreFlowControl(true);
	escPassthroughPio = pio;
	offsetPioReceive = pio_add_program(escPassthroughPio, &onewire_receive_program);
	offsetPioTransmit = pio_add_program(escPassthroughPio, &onewire_transmit_program);
	if (sm == -1) {
		escPassthroughSm = pio_claim_unused_sm(escPassthroughPio, true);
	} else {
		escPassthroughSm = sm;
		pio_claim_sm_mask(escPassthroughPio, 1u << sm);
	}
	if (pinCount > 8) pinCount = 8;
	if (pinCount < 1) pinCount = 1;
	clockFreq = clock_get_hz(clk_sys);
	set_sys_clock_khz(132000, true); // 132 MHz required for PIO
	escCount = pinCount;
	for (int i = 0; i < escCount; i++) {
		externalPinFunctions[i] = gpio_get_function(pins[i]);
		pio_gpio_init(escPassthroughPio, pins[i]);
		gpio_set_pulls(pins[i], true, false);
		passthroughPins[i] = pins[i];
	}
	configPioReceive = onewire_receive_program_get_default_config(offsetPioReceive);
	sm_config_set_set_pins(&configPioReceive, pins[0], 1);
	sm_config_set_in_pins(&configPioReceive, pins[0]);
	sm_config_set_jmp_pin(&configPioReceive, pins[0]);
	sm_config_set_in_shift(&configPioReceive, true, false, 32);
	sm_config_set_clkdiv_int_frac(&configPioReceive, 429, 192);
	configPioTransmit = onewire_transmit_program_get_default_config(offsetPioTransmit);
	sm_config_set_set_pins(&configPioTransmit, pins[0], 1);
	sm_config_set_out_pins(&configPioTransmit, pins[0], 1);
	sm_config_set_out_shift(&configPioTransmit, true, false, 8);
	sm_config_set_clkdiv_int_frac(&configPioTransmit, 429, 192);
	pio_sm_init(escPassthroughPio, escPassthroughSm, offsetPioReceive, &configPioReceive);
	pio_sm_set_enabled(escPassthroughPio, escPassthroughSm, true);
	currentPin = pins[0];
	passthroughSetup = true;
	wasConnected = false;
}
void beginPassthrough(uint8_t pin, PIO pio, int8_t sm) {
	uint8_t pins[1] = {pin};
	beginPassthrough(pins, 1, pio, sm);
}
void beginPassthrough(uint8_t pin, PIO pio) {
	beginPassthrough(pin, pio, -1);
}
void beginPassthrough(uint8_t pin) {
	beginPassthrough(pin, pio0, -1);
}
void beginPassthrough(uint8_t *pins, uint8_t pinCount, PIO pio) {
	beginPassthrough(pins, pinCount, pio, -1);
}
void beginPassthrough(uint8_t *pins, uint8_t pinCount) {
	beginPassthrough(pins, pinCount, pio0, -1);
}
void beginPassthrough(uint8_t *pins, uint8_t pinCount, uint16_t first_len) {
    beginPassthrough(pins, pinCount);
    while(serial_rx_counter > 0) {
    if ((serial_rx[0] == 0x2F) && (serial_rx_counter == serial_buffer_len)) {
			// 4 Way Command
			// 4 Way proceed
			serial_tx_counter = Check_4Way(serial_rx);
			for (uint16_t b = 0; b < serial_tx_counter; b++) {
				Serial.write(serial_rx[b]);
			}
			Serial.flush();
			serial_command = false;
			serial_rx_counter = 0;
			serial_tx_counter = 0;
		} else if (serial_rx[0] == 0x24 && serial_rx[1] == 0x4D && serial_rx[2] == 0x3C) {
			// MSP Command
			// MSP Proceed
			serial_tx_counter = MSP_Check(serial_rx, serial_rx_counter);
			for (uint16_t b = 0; b < serial_tx_counter; b++) {
				Serial.write(serial_rx[b]);
			}
			Serial.flush();
			serial_command = false;
			serial_rx_counter = 0;
			serial_tx_counter = 0;
		}
    }
        resetPassthroughScanState();
}

void endPassthrough() {
	if (!passthroughSetup) {
		return;
	}
	pio_sm_set_enabled(escPassthroughPio, escPassthroughSm, false);
	pio_sm_unclaim(escPassthroughPio, escPassthroughSm);
	set_sys_clock_khz(clockFreq / 1000, false);
	for (int i = 0; i < escCount; i++) {
		if (passthroughPins[i] != 255) {
			gpio_set_function(passthroughPins[i], externalPinFunctions[i]);
		}
		passthroughPins[i] = 255;
		externalPinFunctions[i] = GPIO_FUNC_NULL;
	}
	pio_remove_program(escPassthroughPio, &onewire_receive_program, offsetPioReceive);
	pio_remove_program(escPassthroughPio, &onewire_transmit_program, offsetPioTransmit);
	passthroughSetup = false;
}

uint8_t processPassthrough(void) {
	if (Serial.available()) {
		//gpio_put(25,1);
        delay(5);
		serial_command = true;
		while (Serial.available()) {
			serial_rx[serial_rx_counter] = Serial.read();

			if ((serial_rx_counter == 4) && (serial_rx[0] == 0x2F)) {
				// 4 Way Command: Size (0 = 256) + 7 Byte Overhead
				if (serial_rx[4] == 0) {
					serial_buffer_len = 256 + 7;
				} else {
					serial_buffer_len = serial_rx[4] + 7;
				}
			}
			if ((serial_rx_counter == 3) && (serial_rx[0] == 0x24)) {
				// MSP Command: Size (0 = 0)+ 6 Byte Overhead
				serial_buffer_len = serial_rx[3] + 6;
			}

			serial_rx_counter++;
			if (serial_rx_counter == serial_buffer_len) {
				break;
			}
		}
        //gpio_put(25,0);
	}
	if (serial_command) {
        
		if ((serial_rx[0] == 0x2F) && (serial_rx_counter == serial_buffer_len)) {
			
            // 4 Way Command
			// 4 Way proceed
			serial_tx_counter = Check_4Way(serial_rx);
            //gpio_put(25,1);
			for (uint16_t b = 0; b < serial_tx_counter; b++) {
				Serial.write(serial_rx[b]);
			}
			Serial.flush();
			serial_command = false;
			serial_rx_counter = 0;
			serial_tx_counter = 0;
		} else if (serial_rx[0] == 0x24 && serial_rx[1] == 0x4D && serial_rx[2] == 0x3C) {
			// MSP Command
			// MSP Proceed
			serial_tx_counter = MSP_Check(serial_rx, serial_rx_counter);
			for (uint16_t b = 0; b < serial_tx_counter; b++) {
				Serial.write(serial_rx[b]);
			}
			Serial.flush();
			serial_command = false;
			serial_rx_counter = 0;
			serial_tx_counter = 0;
		}
        gpio_put(25,0);
	}
	if (Serial)
		wasConnected = true;
	else if (wasConnected) {
		wasConnected = false;
		return false;
	}
	return true;
}
bool scanForPassthroughFrame(uint16_t* outLen) {
    const uint16_t MAX_RX = sizeof(serial_rx);
    const uint32_t FRAME_TIMEOUT_MS = 80;   // tolerate USB fragmentation on Windows
    const uint16_t READ_BUDGET = 96;        // cap work per call (library-friendly)

    static uint32_t last_rx_ms = 0;

    if (!outLen) return false;

    // Pull in some bytes (non-blocking, bounded)
    uint16_t budget = READ_BUDGET;
    while (Serial.available() && serial_rx_counter < MAX_RX && budget--) {
        int v = Serial.read();
        if (v < 0) break;
        serial_rx[serial_rx_counter++] = (uint8_t)v;
        last_rx_ms = millis();
    }

    if (serial_rx_counter == 0) {
        serial_buffer_len = 0;
        return false;
    }

    // Timeout: if we started capturing but stalled too long, reset capture state
    if ((millis() - last_rx_ms) > FRAME_TIMEOUT_MS) {
        serial_rx_counter = 0;
        serial_buffer_len = 0;
        return false;
    }

    // Resync: find start byte '$' or 0x2F
    if (serial_rx[0] != 0x24 && serial_rx[0] != 0x2F) {
        uint16_t i = 1;
        for (; i < serial_rx_counter; i++) {
            if (serial_rx[i] == 0x24 || serial_rx[i] == 0x2F) break;
        }
        if (i >= serial_rx_counter) {
            serial_rx_counter = 0;
            serial_buffer_len = 0;
            return false;
        }
        memmove(serial_rx, serial_rx + i, serial_rx_counter - i);
        serial_rx_counter -= i;
        serial_buffer_len = 0;
    }

    // Determine expected length once header is valid and enough bytes are present
    if (serial_buffer_len == 0) {
        if (serial_rx[0] == 0x2F) {
            // 4-way: need >= 5 bytes to get size at [4]
            if (serial_rx_counter < 5) return false;

            uint16_t payload = (serial_rx[4] == 0) ? 256 : serial_rx[4];
            uint16_t total = payload + 7;

            if (total > MAX_RX) {
                // Bad framing; drop one byte and try again next call
                memmove(serial_rx, serial_rx + 1, serial_rx_counter - 1);
                serial_rx_counter -= 1;
                serial_buffer_len = 0;
                return false;
            }
            serial_buffer_len = total;

        } else { // '$' -> MSP candidate
            // Need >= 4 bytes to read size at [3]
            if (serial_rx_counter < 4) return false;

            // Require "$M<"
            if (!(serial_rx_counter >= 3 &&
                  serial_rx[1] == 0x4D &&
                  serial_rx[2] == 0x3C)) {
                // Not MSP; drop '$' and rescan
                memmove(serial_rx, serial_rx + 1, serial_rx_counter - 1);
                serial_rx_counter -= 1;
                serial_buffer_len = 0;
                return false;
            }

            uint16_t payload = serial_rx[3];
            uint16_t total = payload + 6; // $ M < size cmd [payload...] checksum

            if (total > MAX_RX) {
                memmove(serial_rx, serial_rx + 1, serial_rx_counter - 1);
                serial_rx_counter -= 1;
                serial_buffer_len = 0;
                return false;
            }
            serial_buffer_len = total;
        }
    }

    // Full frame captured?
    if (serial_buffer_len != 0 && serial_rx_counter >= serial_buffer_len) {
        // If we have extra bytes after the frame, keep them for later captures.
        // For "capture first frame" use-case, you usually copy out the first frame
        // and then reset state, but this keeps it robust if you want to continue scanning.
        *outLen = serial_buffer_len;
        return true;
    }

    return false;
}

// Call this after you copy out the captured frame (to "pending") if you want
// to discard any extra bytes and start fresh.
void resetPassthroughScanState() {
    serial_rx_counter = 0;
    serial_buffer_len = 0;
}
/*uint8_t processPassthrough(void) {
    // Tune these if you want
    const uint32_t FRAME_TIMEOUT_MS = 30;     // reset partial frame if stalled
    const uint16_t MAX_RX = sizeof(serial_rx);

    static uint32_t last_rx_ms = 0;

    // 1) Pull in any available bytes (but don't block forever)
    while (Serial.available() && serial_rx_counter < MAX_RX) {
        int v = Serial.read();
        if (v < 0) break;
        serial_rx[serial_rx_counter++] = (uint8_t)v;
        last_rx_ms = millis();
    }

    // If we have nothing, nothing to do.
    if (serial_rx_counter == 0) {
        return true;
    }

    // 2) If partial frame is stuck too long, reset (prevents wedging)
    if ((millis() - last_rx_ms) > FRAME_TIMEOUT_MS) {
        serial_rx_counter = 0;
        serial_buffer_len = 0;
        serial_command = false;
        return true;
    }

    // 3) Resync: ensure buffer[0] is start of a known frame ('$' or 0x2F)
    // Scan for next plausible start byte if needed.
    if (serial_rx[0] != 0x24 && serial_rx[0] != 0x2F) {
        uint16_t i = 1;
        for (; i < serial_rx_counter; i++) {
            if (serial_rx[i] == 0x24 || serial_rx[i] == 0x2F) break;
        }
        // Drop bytes before the candidate start
        if (i >= serial_rx_counter) {
            serial_rx_counter = 0;
            serial_buffer_len = 0;
            serial_command = false;
            return true;
        }
        memmove(serial_rx, serial_rx + i, serial_rx_counter - i);
        serial_rx_counter -= i;
        serial_buffer_len = 0;
        serial_command = false;
    }

    // 4) Determine expected frame length once enough header bytes are present
    // Only set serial_buffer_len when header is confirmed valid.
    if (serial_buffer_len == 0) {
        if (serial_rx[0] == 0x2F) {
            // 4-way: need at least 5 bytes to read payload size at [4]
            if (serial_rx_counter >= 5) {
                uint16_t payload = (serial_rx[4] == 0) ? 256 : serial_rx[4];
                serial_buffer_len = payload + 7; // overhead
                // sanity
                if (serial_buffer_len > MAX_RX) {
                    // bad length -> resync by dropping first byte
                    memmove(serial_rx, serial_rx + 1, serial_rx_counter - 1);
                    serial_rx_counter -= 1;
                    serial_buffer_len = 0;
                    serial_command = false;
                    return true;
                }
            } else {
                // Not enough header yet
                return true;
            }
        } else if (serial_rx[0] == 0x24) {
            // MSP: require "$M<" header and at least 4 bytes to read size at [3]
            if (serial_rx_counter >= 4) {
                if (serial_rx_counter >= 3 &&
                    serial_rx[1] == 0x4D && serial_rx[2] == 0x3C) {

                    uint16_t payload = serial_rx[3];
                    serial_buffer_len = payload + 6;
                    if (serial_buffer_len > MAX_RX) {
                        // bad length -> resync by dropping first byte
                        memmove(serial_rx, serial_rx + 1, serial_rx_counter - 1);
                        serial_rx_counter -= 1;
                        serial_buffer_len = 0;
                        serial_command = false;
                        return true;
                    }
                } else {
                    // Not actually MSP header, resync by dropping '$' and continue next call
                    memmove(serial_rx, serial_rx + 1, serial_rx_counter - 1);
                    serial_rx_counter -= 1;
                    serial_buffer_len = 0;
                    serial_command = false;
                    return true;
                }
            } else {
                return true;
            }
        }
    }

    // 5) If we don't have a full frame yet, wait for more bytes next call
    if (serial_buffer_len == 0 || serial_rx_counter < serial_buffer_len) {
        return true;
    }

    // 6) We have at least one full frame at the front of
	 // Process ONLY ONE frame per call (as requested).
    serial_command = true;

    if (serial_rx[0] == 0x2F) {
        // 4-way
        serial_tx_counter = Check_4Way(serial_rx);

        for (uint16_t b = 0; b < serial_tx_counter; b++) {
            Serial.write(serial_rx[b]);
        }
        Serial.flush();
    } else {
        // MSP ($M<)
        serial_tx_counter = MSP_Check(serial_rx, (uint8_t)serial_buffer_len);

        for (uint16_t b = 0; b < serial_tx_counter; b++) {
            Serial.write(serial_rx[b]);
        }
        Serial.flush();
    }

    // 7) Remove processed frame from buffer (keep any extra bytes for next call)
    uint16_t remaining = serial_rx_counter - serial_buffer_len;
    if (remaining > 0) {
        memmove(serial_rx, serial_rx + serial_buffer_len, remaining);
    }
    serial_rx_counter = remaining;

    // reset for next frame
    serial_buffer_len = 0;
    serial_command = false;
    serial_tx_counter = 0;

    return true;
}*/
