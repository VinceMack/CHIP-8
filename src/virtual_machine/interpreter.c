#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <SDL.h>          
#include "hardware_emulator.h"

// --- CHIP-8 SYSTEM CONSTANTS ---
#define MEMORY_SIZE 4096
#define REGISTER_COUNT 16
#define STACK_SIZE 16
#define DISPLAY_WIDTH 64
#define DISPLAY_HEIGHT 32
#define KEYPAD_SIZE 16

#define ROM_START_ADDRESS 0x200
#define FONT_START_ADDRESS 0x050

// The standard CHIP-8 font
static const uint8_t fontset[80] = {
    0xF0, 0x90, 0x90, 0x90, 0xF0, // 0
    0x20, 0x60, 0x20, 0x20, 0x70, // 1
    0xF0, 0x10, 0xF0, 0x80, 0xF0, // 2
    0xF0, 0x10, 0xF0, 0x10, 0xF0, // 3
    0x90, 0x90, 0xF0, 0x10, 0x10, // 4
    0xF0, 0x80, 0xF0, 0x10, 0xF0, // 5
    0xF0, 0x80, 0xF0, 0x90, 0xF0, // 6
    0xF0, 0x10, 0x20, 0x40, 0x40, // 7
    0xF0, 0x90, 0xF0, 0x90, 0xF0, // 8
    0xF0, 0x90, 0xF0, 0x10, 0xF0, // 9
    0xF0, 0x90, 0xF0, 0x90, 0x90, // A
    0xE0, 0x90, 0xE0, 0x90, 0xE0, // B
    0xF0, 0x80, 0x80, 0x80, 0xF0, // C
    0xE0, 0x90, 0x90, 0x90, 0xE0, // D
    0xF0, 0x80, 0xF0, 0x80, 0xF0, // E
    0xF0, 0x80, 0xF0, 0x80, 0x80  // F
};

// --- ENCAPSULATED SYSTEM STATE ---
typedef struct {
    uint8_t  memory[MEMORY_SIZE];
    uint8_t  V[REGISTER_COUNT];
    uint16_t I;
    uint16_t PC;
    uint16_t stack[STACK_SIZE];
    uint8_t  SP;
    uint8_t  delay_timer;
    uint8_t  sound_timer;
    bool     display[DISPLAY_WIDTH * DISPLAY_HEIGHT];
    bool     keypad[KEYPAD_SIZE];
} Chip8;

// --- INSTRUCTION STRUCTURE ---
typedef struct {
    uint16_t opcode;
    uint8_t  category; // 1st nibble
    uint8_t  X;        // 2nd nibble
    uint8_t  Y;        // 3rd nibble
    uint8_t  N;        // 4th nibble
    uint8_t  NN;       // 2nd byte
    uint16_t NNN;      // 2nd, 3rd, 4th nibbles
} Instruction;

// Puts the virtual machine in a clean, empty state
void reset(Chip8* cpu) {
    // Zero out the entire struct safely
    memset(cpu, 0, sizeof(Chip8));

    // Initialize pointers
    cpu->PC = ROM_START_ADDRESS;
    
    // Load the font into memory
    memcpy(&cpu->memory[FONT_START_ADDRESS], fontset, sizeof(fontset));
}

// Loads a ROM file into the CPU's memory. Returns true on success.
bool load_rom(Chip8* cpu, const char* path_to_rom) {
    FILE* rom = fopen(path_to_rom, "rb");
    if (rom == NULL) {
        fprintf(stderr, "Error: Could not open ROM file %s\n", path_to_rom);
        return false;
    }

    fseek(rom, 0, SEEK_END);
    long rom_size = ftell(rom);
    rewind(rom);

    long max_size = MEMORY_SIZE - ROM_START_ADDRESS;
    if (rom_size > max_size) {
        fprintf(stderr, "Error: ROM file is too large to fit in memory.\n");
        fclose(rom);
        return false; 
    }

    size_t bytes_read = fread(&cpu->memory[ROM_START_ADDRESS], 1, rom_size, rom);
    fclose(rom);

    if (bytes_read != (size_t)rom_size) {
        fprintf(stderr, "Error: Failed to read the entire ROM.\n");
        return false;
    }

    return true;
}

// Decode Phase
Instruction decode(uint16_t opcode) {
    Instruction instr;
    instr.opcode   = opcode;
    instr.category = (opcode & 0xF000) >> 12;
    instr.X        = (opcode & 0x0F00) >> 8;
    instr.Y        = (opcode & 0x00F0) >> 4;
    instr.N        = (opcode & 0x000F);
    instr.NN       = (opcode & 0x00FF);
    instr.NNN      = (opcode & 0x0FFF);
    return instr;
}

// Execute Phase
void execute(Chip8* cpu, Instruction instr) {
    switch (instr.category) {
        case 0x0:
            switch (instr.NN) {
                case 0xE0: /* 0x00E0 - Clear the display */
                    memset(cpu->display, 0, sizeof(cpu->display));
                    break;
                case 0xEE: /* 0x00EE - Return from subroutine */
                    cpu->SP--;
                    cpu->PC = cpu->stack[cpu->SP];
                    break;
                default: printf("Unknown opcode: 0x%X\n", instr.opcode); break;
            }
            break;

        case 0x1: /* 0x1NNN - Jump to address NNN */
            cpu->PC = instr.NNN;
            break;
        case 0x2: /* 0x2NNN - Call subroutine at NNN */
            cpu->stack[cpu->SP] = cpu->PC;
            cpu->SP++;
            cpu->PC = instr.NNN;
            break;
        case 0x3: /* 0x3XNN - Skip next if VX == NN */
            if (cpu->V[instr.X] == instr.NN) {
                cpu->PC += 2;
            }
            break;
        case 0x4: /* 0x4XNN - Skip next if VX != NN */
            if (cpu->V[instr.X] != instr.NN) {
                cpu->PC += 2;
            }
            break;
        case 0x5: /* 0x5XY0 - Skip next if VX == VY */
            if (cpu->V[instr.X] == cpu->V[instr.Y]) {
                cpu->PC += 2;
            }
            break;
        case 0x6: /* 0x6XNN - Set VX = NN */
            cpu->V[instr.X] = instr.NN;
            break;
        case 0x7: /* 0x7XNN - Add NN to VX */
            cpu->V[instr.X] += instr.NN;
            break;
        case 0x8:
            switch (instr.N) {
                case 0x0: /* 0x8XY0 - Set VX = VY */
                    cpu->V[instr.X] = cpu->V[instr.Y]; 
                    break;
                case 0x1: /* 0x8XY1 - VX = VX OR VY */ 
                    cpu->V[instr.X] |= cpu->V[instr.Y];
                    break;
                case 0x2: /* 0x8XY2 - VX = VX AND VY */ 
                    cpu->V[instr.X] &= cpu->V[instr.Y];
                    break;
                case 0x3: /* 0x8XY3 - VX = VX XOR VY */ 
                    cpu->V[instr.X] ^= cpu->V[instr.Y];
                    break;
                case 0x4: { /* 0x8XY4 - Add (VX = VX + VY, set VF) */ 
                    uint16_t sum = cpu->V[instr.X] + cpu->V[instr.Y];
                    cpu->V[instr.X] = sum & 0xFF; // Keep only the lowest 8 bits
                    cpu->V[0xF] = (sum > 255) ? 1 : 0;
                    break;
                }
                case 0x5: { /* 0x8XY5 - Subtract (VX = VX - VY, set VF) */ 
                    uint8_t flag = (cpu->V[instr.X] >= cpu->V[instr.Y]) ? 1 : 0;
                    cpu->V[instr.X] -= cpu->V[instr.Y];
                    cpu->V[0xF] = flag;
                    break;
                }
                case 0x6: { /* 0x8XY6 - Shift Right */ 
                    uint8_t lsb = cpu->V[instr.X] & 1; // Extract the least significant bit
                    cpu->V[instr.X] >>= 1;
                    cpu->V[0xF] = lsb;
                    break;
                }
                case 0x7: { /* 0x8XY7 - Subtract (VX = VY - VX, set VF) */ 
                    uint8_t flag = (cpu->V[instr.Y] >= cpu->V[instr.X]) ? 1 : 0;
                    cpu->V[instr.X] = cpu->V[instr.Y] - cpu->V[instr.X];
                    cpu->V[0xF] = flag;
                    break;
                }
                case 0xE: { /* 0x8XYE - Shift Left */ 
                    uint8_t msb = (cpu->V[instr.X] >> 7) & 1; // Extract the most significant bit
                    cpu->V[instr.X] <<= 1;
                    cpu->V[0xF] = msb;
                    break;
                }
                default: printf("Unknown opcode: 0x%X\n", instr.opcode); break;
            }
            break;

        case 0x9: /* 0x9XY0 - Skip next if VX != VY */
            if (cpu->V[instr.X] != cpu->V[instr.Y]) {
                cpu->PC += 2;
            }
            break;
        case 0xA: /* 0xANNN - Set I = NNN */
            cpu->I = instr.NNN;
            break;
        case 0xB: /* 0xBNNN - Jump to address NNN + V0 */
            cpu->PC = instr.NNN + cpu->V[0];
            break;
        case 0xC: /* 0xCXNN - Set VX = random byte AND NN */
            cpu->V[instr.X] = (rand() % 256) & instr.NN;
            break;
        case 0xD: /* 0xDXYN - Draw sprite at (VX, VY) */
            // 1. Get the starting coordinates and wrap them if they are out of bounds
            uint8_t x_pos = cpu->V[instr.X] % DISPLAY_WIDTH;
            uint8_t y_pos = cpu->V[instr.Y] % DISPLAY_HEIGHT;

            // 2. Reset the collision flag to 0
            cpu->V[0xF] = 0;

            // 3. Loop over each row of the sprite (N rows tall)
            for (int row = 0; row < instr.N; row++) {
                
                // Clipping: Stop drawing if the row goes off the bottom of the screen
                if (y_pos + row >= DISPLAY_HEIGHT) {
                    break;
                }

                // Fetch the sprite byte from memory
                uint8_t sprite_byte = cpu->memory[cpu->I + row];

                // 4. Loop over the 8 pixels (bits) in this sprite row
                for (int col = 0; col < 8; col++) {
                    
                    // Clipping: Stop drawing if the column goes off the right of the screen
                    if (x_pos + col >= DISPLAY_WIDTH) {
                        break;
                    }

                    // Extract the current bit. 0x80 is 10000000 in binary. 
                    // We shift it right by 'col' to check each bit from left to right.
                    uint8_t sprite_pixel = sprite_byte & (0x80 >> col);

                    // If the sprite pixel is ON (not 0)
                    if (sprite_pixel != 0) {
                        
                        // Calculate the 1D array index for our 64x32 display
                        int display_idx = (y_pos + row) * DISPLAY_WIDTH + (x_pos + col);

                        // If the pixel on the screen is already ON, we have a collision
                        if (cpu->display[display_idx]) {
                            cpu->V[0xF] = 1;
                        }

                        // XOR the sprite pixel onto the display screen
                        // (If it was ON, it turns OFF. If OFF, it turns ON)
                        cpu->display[display_idx] ^= true;
                    }
                }
            }
            break;
        case 0xE:
            switch (instr.NN) {
                case 0x9E: /* 0xEX9E - Skip next if key VX is pressed */
                    if (cpu->keypad[cpu->V[instr.X]]) {
                        cpu->PC += 2;
                    }
                    break;
                case 0xA1: /* 0xEXA1 - Skip next if key VX is NOT pressed */
                    if (!cpu->keypad[cpu->V[instr.X]]) {
                        cpu->PC += 2;
                    }
                    break;
                default: printf("Unknown opcode: 0x%X\n", instr.opcode); break;
            }
            break;

        case 0xF:
            switch (instr.NN) {
                case 0x07: /* 0xFX07 - Set VX = delay timer value */
                    cpu->V[instr.X] = cpu->delay_timer;
                    break;
                case 0x0A: { /* 0xFX0A - Wait for key press, store in VX */
                    bool key_pressed = false;
                    for (uint8_t i = 0; i < KEYPAD_SIZE; i++) {
                        if (cpu->keypad[i]) {
                            cpu->V[instr.X] = i;
                            key_pressed = true;
                            break;
                        }
                    }
                    // Re-execute this instruction until a key is pressed
                    if (!key_pressed) {
                        cpu->PC -= 2;
                    }
                    break;
                }
                case 0x15: /* 0xFX15 - Set delay timer = VX */
                    cpu->delay_timer = cpu->V[instr.X];
                    break;
                case 0x18: /* 0xFX18 - Set sound timer = VX */
                    cpu->sound_timer = cpu->V[instr.X];
                    break;
                case 0x1E: /* 0xFX1E - Add VX to I */
                    cpu->I += cpu->V[instr.X];
                    break;
                case 0x29: /* 0xFX29 - Set I to font sprite for digit VX */
                    cpu->I = FONT_START_ADDRESS + (cpu->V[instr.X] & 0xF) * 5;
                    break;
                case 0x33: /* 0xFX33 - Store BCD of VX */
                    cpu->memory[cpu->I]     = cpu->V[instr.X] / 100;
                    cpu->memory[cpu->I + 1] = (cpu->V[instr.X] / 10) % 10;
                    cpu->memory[cpu->I + 2] = cpu->V[instr.X] % 10;
                    break;
                case 0x55: /* 0xFX55 - Store registers V0-VX in memory */
                    for (int i = 0; i <= instr.X; i++) {
                        cpu->memory[cpu->I + i] = cpu->V[i];
                    }
                    break;
                case 0x65: /* 0xFX65 - Read registers V0-VX from memory */
                    for (int i = 0; i <= instr.X; i++) {
                        cpu->V[i] = cpu->memory[cpu->I + i];
                    }
                    break;
                default: printf("Unknown opcode: 0x%X\n", instr.opcode); break;
            }
            break;

        default:
            printf("Unknown opcode: 0x%X\n", instr.opcode);
            break;
    }
}

// CPU Cycle Function
void emulate_cycle(Chip8* cpu) {
    // 1. Fetch
    uint16_t opcode = (cpu->memory[cpu->PC] << 8) | cpu->memory[cpu->PC + 1];
    cpu->PC += 2;

    // 2. Decode
    Instruction instr = decode(opcode);

    // 3. Execute
    execute(cpu, instr);
}

int main(int argc, char** argv) {

    setvbuf(stdout, NULL, _IONBF, 0);

    printf("1. Program started!\n");

    if (argc < 2) {
        fprintf(stderr, "Usage: %s <path_to_rom>\n", argv[0]);
        return EXIT_FAILURE;
    }

    srand((unsigned int)time(NULL));

    Chip8 cpu;
    reset(&cpu);

    printf("2. Loading ROM...\n");
    if (!load_rom(&cpu, argv[1])) {
        // Error message is already printed inside load_rom
        return EXIT_FAILURE;
    }

    printf("3. Initializing Display...\n");
    if (!init_display()) {
        return EXIT_FAILURE;
    }

    printf("3. Entering main loop...\n");
    bool is_running = true;
    
    // Store the time of the last 60Hz tick
    uint32_t last_tick = SDL_GetTicks();

    while (is_running) {
        // Pass the keypad to capture user input
        is_running = process_events(cpu.keypad);

        // Emulate 1 CPU cycle
        emulate_cycle(&cpu);

        // Check if 16 milliseconds (~60Hz) have passed since the last tick
        uint32_t current_time = SDL_GetTicks();
        if (current_time - last_tick >= 16) {
            
            // Decrement timers
            if (cpu.delay_timer > 0) cpu.delay_timer--;
            if (cpu.sound_timer > 0) cpu.sound_timer--;

            // Render the screen at 60fps
            update_display(cpu.display);
            
            last_tick = current_time;
        }
        
        // Delay to prevent CPU from running too fast
        SDL_Delay(2);
    }

    cleanup_display();
    return EXIT_SUCCESS;
}