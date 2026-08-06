#include <SDL2/SDL.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define DISPLAY_WIDTH 64
#define DISPLAY_HEIGHT 32
#define WINDOW_SCALE 15 // Scales the 64x32 display to 960x480

// Global SDL variables
static SDL_Window* window = NULL;
static SDL_Renderer* renderer = NULL;
static SDL_Texture* texture = NULL;

// Initialize SDL, the window, the renderer, and the texture
bool init_display() {
    if (SDL_Init(SDL_INIT_VIDEO) < 0) {
        fprintf(stderr, "SDL could not initialize! SDL_Error: %s\n", SDL_GetError());
        return false;
    }

    // Create a scaled-up window
    window = SDL_CreateWindow(
        "CHIP-8 Emulator",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        DISPLAY_WIDTH * WINDOW_SCALE,
        DISPLAY_HEIGHT * WINDOW_SCALE,
        SDL_WINDOW_SHOWN
    );

    if (window == NULL) {
        fprintf(stderr, "Window could not be created! SDL_Error: %s\n", SDL_GetError());
        return false;
    }

    // Create hardware-accelerated renderer
    renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED);
    if (renderer == NULL) {
        fprintf(stderr, "Renderer could not be created! SDL_Error: %s\n", SDL_GetError());
        return false;
    }

    // Create a texture that we will stream our pixel data into
    texture = SDL_CreateTexture(
        renderer,
        SDL_PIXELFORMAT_ARGB8888,
        SDL_TEXTUREACCESS_STREAMING,
        DISPLAY_WIDTH,
        DISPLAY_HEIGHT
    );

    if (texture == NULL) {
        fprintf(stderr, "Texture could not be created! SDL_Error: %s\n", SDL_GetError());
        return false;
    }

    return true;
}

// Read the CHIP-8 display array and render it to the screen
void update_display(const bool* chip8_display) {
    // CHIP-8 has 1-bit graphics, but SDL expects 32-bit color. 
    // We create a temporary buffer to hold the converted pixels.
    uint32_t pixels[DISPLAY_WIDTH * DISPLAY_HEIGHT];

    for (int i = 0; i < DISPLAY_WIDTH * DISPLAY_HEIGHT; i++) {
        // If the CHIP-8 pixel is true, make it White (0xFFFFFFFF)
        // If it's false, make it Black (0xFF000000)
        pixels[i] = chip8_display[i] ? 0xFFFFFFFF : 0xFF000000;
    }

    // Update the SDL texture with our pixel buffer
    SDL_UpdateTexture(texture, NULL, pixels, DISPLAY_WIDTH * sizeof(uint32_t));

    // Clear the screen and render the updated texture
    SDL_RenderClear(renderer);
    SDL_RenderCopy(renderer, texture, NULL, NULL);
    SDL_RenderPresent(renderer);
}

// Process SDL window events (like clicking the 'X' button to close)
bool process_events(bool* keypad) {
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
        if (event.type == SDL_QUIT) {
            return false; // Exit
        }
        
        // Handle Key Presses and Releases
        if (event.type == SDL_KEYDOWN || event.type == SDL_KEYUP) {
            bool is_pressed = (event.type == SDL_KEYDOWN);
            switch (event.key.keysym.sym) {
                // Top row: 1 2 3 4 -> 1 2 3 C
                case SDLK_1: keypad[0x1] = is_pressed; break;
                case SDLK_2: keypad[0x2] = is_pressed; break;
                case SDLK_3: keypad[0x3] = is_pressed; break;
                case SDLK_4: keypad[0xC] = is_pressed; break;
                // Second row: Q W E R -> 4 5 6 D
                case SDLK_q: keypad[0x4] = is_pressed; break;
                case SDLK_w: keypad[0x5] = is_pressed; break;
                case SDLK_e: keypad[0x6] = is_pressed; break;
                case SDLK_r: keypad[0xD] = is_pressed; break;
                // Third row: A S D F -> 7 8 9 E
                case SDLK_a: keypad[0x7] = is_pressed; break;
                case SDLK_s: keypad[0x8] = is_pressed; break;
                case SDLK_d: keypad[0x9] = is_pressed; break;
                case SDLK_f: keypad[0xE] = is_pressed; break;
                // Bottom row: Z X C V -> A 0 B F
                case SDLK_z: keypad[0xA] = is_pressed; break;
                case SDLK_x: keypad[0x0] = is_pressed; break;
                case SDLK_c: keypad[0xB] = is_pressed; break;
                case SDLK_v: keypad[0xF] = is_pressed; break;
            }
        }
    }
    return true; // Keep running
}

// Clean up SDL resources before exiting
void cleanup_display() {
    if (texture) SDL_DestroyTexture(texture);
    if (renderer) SDL_DestroyRenderer(renderer);
    if (window) SDL_DestroyWindow(window);
    SDL_Quit();
}