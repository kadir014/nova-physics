/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "common.h"
#include "gl.h"
#include "clock.h"
#include "profiler_graph.h"

// I wish #include "demos/*.h" was a standard :(
#include "demos/demo_stack.h"
#include "demos/demo_compound.h"
#include "demos/demo_pyramid.h"
#include "demos/demo_softbody.h"
#include "demos/demo_rocks.h"
#include "demos/demo_tiles.h"

#include "demos/demo_distance_constraint.h"
#include "demos/demo_hinge_constraint.h"
#include "demos/demo_spline_constraint.h"

#include "demos/demo_solver_events.h"
#include "demos/demo_one_way_platform.h"
#include "demos/demo_contact_removal.h"

#include "demos/demo_bouncing.h"
#include "demos/demo_friction.h"
#include "demos/demo_damping.h"
#include "demos/demo_density.h"
#include "demos/demo_topdown_friction.h"

#include "demos/demo_query_aabb.h"
#include "demos/demo_query_point.h"
#include "demos/demo_raycast.h"

#include "demos/demo_createdestroy.h"
#include "demos/demo_spring_grid.h"
#include "demos/demo_shape_pit.h"
#include "demos/demo_compounds.h"
#include "demos/demo_far_world.h"

#include "demos/demo_mpm_paddle.h"
#include "demos/demo_mpm_utube.h"
#include "demos/demo_mpm_elasticrod.h"

/**
 * @file examples/main.c
 * 
 * This file is just the entry point for the opengl app and is pretty crowded.
 * If you are looking individual demos go to demos/ subfolder.
 */

// ~1.5 MB for UI
#define NUKLEAR_MAX_VERTEX_MEMORY  (1024 * 1024)
#define NUKLEAR_MAX_ELEMENT_MEMORY (512 * 1024)

// 1,048,576 * 24 * 4(bytes) = ~96 MBs of pre allocated vertex memory
#define EXAMPLE_MAX_TRIANGlES (1024 * 1024)
#define EXAMPLE_MAX_TRI_VERTICES EXAMPLE_MAX_TRIANGlES * 6
#define EXAMPLE_MAX_TRI_COLORS EXAMPLE_MAX_TRIANGlES * 4 * 3
#define EXAMPLE_MAX_LINE_VERTICES EXAMPLE_MAX_TRIANGlES * 2
#define EXAMPLE_MAX_LINE_COLORS EXAMPLE_MAX_TRIANGlES * 4

#define CIRCLE_VERTICES 20

#define ZOOM_SCALE 0.075f


ExampleEntry example_entries[EXAMPLE_MAX_ENTRIES] = {NULL};
size_t example_count = 0;
size_t current_example = 0;

void ExampleEntry_register(
    char *name,
    ExampleCallback setup,
    ExampleCallback update
) {
    example_entries[example_count++] = (ExampleEntry){
        .name=name,
        .setup=setup,
        .update=update
    };
}

void ExampleContext_apply_settings(
    ExampleContext *example,
    ExampleSettings settings
) {
    example->window_width = settings.window_width;
    example->window_height = settings.window_height;
}

void ExampleContext_reset(ExampleContext *example) {
    nvSpace_clear(example->space, true, true);
    nvSpace_set_gravity(example->space, NV_VECTOR2(0.0f, 9.81f));
    
    example->mouse_cons = NULL;
    example->step = 0;

    nvContactListener contact_listener = {0};
    nvSpace_set_contact_listener(example->space, contact_listener, NULL);

    nvSolverListener solver_listener = {0};
    nvSpace_set_solver_listener(example->space, solver_listener, NULL);

    #ifdef NV_MPM_EXTENSION
        nvMPMSpace_clear(example->mpm);
    #endif
    
    example_entries[current_example].setup(example);
}

void setup_ui(ExampleContext *example) {
    example->ui_ctx = nk_sdl_init(example->window);

    struct nk_color accent = nk_rgb(
        (int)(example->theme.ui_accent.r * 255.0),
        (int)(example->theme.ui_accent.g * 255.0),
        (int)(example->theme.ui_accent.b * 255.0)
    );
    struct nk_color accent_light = nk_rgb(
        (int)((example->theme.ui_accent.r + 0.1) * 255.0),
        (int)((example->theme.ui_accent.g + 0.1) * 255.0),
        (int)((example->theme.ui_accent.b + 0.1) * 255.0)
    );
    struct nk_color text = nk_rgb(
        (int)(example->theme.ui_text.r * 255.0),
        (int)(example->theme.ui_text.g * 255.0),
        (int)(example->theme.ui_text.b * 255.0)
    );

    example->ui_ctx->style.window.fixed_background = nk_style_item_color(nk_rgba(17, 17, 20, 210));
    example->ui_ctx->style.window.border = 0;
    example->ui_ctx->style.window.header.active = nk_style_item_color(accent);
    example->ui_ctx->style.window.header.normal = nk_style_item_color(accent);
    example->ui_ctx->style.window.header.label_active = text;
    example->ui_ctx->style.window.header.label_normal = text;
    example->ui_ctx->style.window.header.label_padding = (struct nk_vec2){5.0, 2.0};
    example->ui_ctx->style.window.header.minimize_button.text_active = text;
    example->ui_ctx->style.window.header.minimize_button.text_normal = text;
    example->ui_ctx->style.window.header.minimize_button.text_hover = text;
    example->ui_ctx->style.window.header.minimize_button.active = nk_style_item_color(nk_rgba(255, 255, 255, 80));
    example->ui_ctx->style.window.header.minimize_button.hover = nk_style_item_color(nk_rgba(255, 255, 255, 80));
    example->ui_ctx->style.window.header.minimize_button.normal = nk_style_item_color(nk_rgba(0, 0, 0, 0));
    example->ui_ctx->style.window.header.padding = (struct nk_vec2){5.0, 2.0};
    example->ui_ctx->style.window.padding = (struct nk_vec2){5.0, 6.0};
    example->ui_ctx->style.text.color = text;

    example->ui_ctx->style.button.rounding = 0;
    example->ui_ctx->style.button.active = nk_style_item_color(accent);
    example->ui_ctx->style.button.text_active = text;
    example->ui_ctx->style.button.text_normal = text;
    example->ui_ctx->style.button.text_hover = text;

    example->ui_ctx->style.checkbox.text_active = text;
    example->ui_ctx->style.checkbox.text_normal = text;
    example->ui_ctx->style.checkbox.text_hover = text;
    example->ui_ctx->style.checkbox.padding = (struct nk_vec2){3.0, 3.0};
    example->ui_ctx->style.checkbox.active = nk_style_item_color(nk_rgb(37, 36, 38));
    example->ui_ctx->style.checkbox.hover = nk_style_item_color(nk_rgb(55, 53, 56));
    example->ui_ctx->style.checkbox.normal = nk_style_item_color(nk_rgb(37, 36, 38));
    example->ui_ctx->style.checkbox.cursor_normal = nk_style_item_color(accent);
    example->ui_ctx->style.checkbox.cursor_hover = nk_style_item_color(accent);

    example->ui_ctx->style.option.text_active = text;
    example->ui_ctx->style.option.text_normal = text;
    example->ui_ctx->style.option.text_hover = text;
    example->ui_ctx->style.option.active = nk_style_item_color(nk_rgb(37, 36, 38));
    example->ui_ctx->style.option.hover = nk_style_item_color(nk_rgb(55, 53, 56));
    example->ui_ctx->style.option.normal = nk_style_item_color(nk_rgb(37, 36, 38));
    example->ui_ctx->style.option.cursor_normal = nk_style_item_color(accent);
    example->ui_ctx->style.option.cursor_hover = nk_style_item_color(accent);

    example->ui_ctx->style.slider.cursor_normal = nk_style_item_color(accent);
    example->ui_ctx->style.slider.cursor_hover = nk_style_item_color(accent_light);
    example->ui_ctx->style.slider.cursor_active = nk_style_item_color(accent_light);
    example->ui_ctx->style.slider.bar_filled = accent;

    example->ui_ctx->style.tab.node_maximize_button.active = nk_style_item_color(nk_rgba(0, 0, 0, 0));
    example->ui_ctx->style.tab.node_maximize_button.normal = nk_style_item_color(nk_rgba(0, 0, 0, 0));
    example->ui_ctx->style.tab.node_maximize_button.hover = nk_style_item_color(nk_rgba(0, 0, 0, 0));
    example->ui_ctx->style.tab.node_minimize_button.active = nk_style_item_color(nk_rgba(0, 0, 0, 0));
    example->ui_ctx->style.tab.node_minimize_button.normal = nk_style_item_color(nk_rgba(0, 0, 0, 0));
    example->ui_ctx->style.tab.node_minimize_button.hover = nk_style_item_color(nk_rgba(0, 0, 0, 0));
    example->ui_ctx->style.tab.indent = 12.0;

    // for nuklear to handle non-ascii characters too
    static const nk_rune non_ascii_ranges[] = {
        0x0020, 0x00FF, // Basic Latin + Latin-1 Supplement
        0x0370, 0x03FF, // Greek and Coptic
        0               // Must be 0-terminated
    };

    struct nk_font_atlas *atlas;
    nk_sdl_font_stash_begin(&atlas);
    struct nk_font *font;

    struct nk_font_config config = nk_font_config(16.0f);
    config.range = non_ascii_ranges;

    FILE *f = fopen("assets/FiraCode-Medium.ttf", "r");
    if (f) {
        fclose(f);
        font = nk_font_atlas_add_from_file(atlas, "assets/FiraCode-Medium.ttf", 16, &config);
    }
    else {
        // Try root/examples/
        f = fopen("../examples/assets/FiraCode-Medium.ttf", "r");

        if (f) {
            fclose(f);
            font = nk_font_atlas_add_from_file(atlas, "../examples/assets/FiraCode-Medium.ttf", 16, &config);
        }
        // Couldn't find the font anywhere, fallback to default
        else {
            font = nk_font_atlas_add_default(atlas, 16, &config);
            printf("Couldn't access 'assets/FiraCode-Medium.ttf', using the default font.\n");
        }
    }

    nk_sdl_font_stash_end();

    nk_style_set_font(example->ui_ctx, &font->handle);
}


void polygon_visitor(
    nvVector2 vertices[NV_POLYGON_MAX_VERTICES],
    size_t num_vertices,
    struct nvSpace *space,
    nvRigidBody *body,
    nvShape *shape,
    void *user_arg
) {
    ExampleContext *example = (ExampleContext *)user_arg;

    double r, g, b;
    if (body->type == nvRigidBodyType_DYNAMIC) {
        r = example->theme.dynamic_body.r;
        g = example->theme.dynamic_body.g;
        b = example->theme.dynamic_body.b;
    }
    else {
        r = example->theme.static_body.r;
        g = example->theme.static_body.g;
        b = example->theme.static_body.b;
    }

    // User data is not NULL, this is used to color the bodies in example demos
    if (body->user_data) {
        r = 0.349;
        g = 1.0;
        b = 0.705;
    }

    // Check polygon validity
    for (size_t i = 0; i < num_vertices; i++) {
        nvVector2 va = vertices[i];
        nvVector2 vb = vertices[(i + 1) % num_vertices];
        nvVector2 vc = vertices[(i + 2) % num_vertices];

        if (nv_triangle_winding((nvVector2[3]){va, vb, vc}) != 1) {
            r = 1.0;
            g = 0.2;
            b = 0.0;
            break;
        }
    }

    nvVector2 v0 = vertices[0];
    nvVector2 v0t = world_to_screen(example, v0);
    v0t = normalize_coords(example, v0t);

    for (size_t j = 0; j < num_vertices - 2; j++) {
        nvVector2 v1 = vertices[j + 1];
        nvVector2 v2 = vertices[j + 2];

        nvVector2 v1t = world_to_screen(example, v1);
        nvVector2 v2t = world_to_screen(example, v2);

        v1t = normalize_coords(example, v1t);
        v2t = normalize_coords(example, v2t);

        ADD_TRIANGLE_(
            v0t.x, v0t.y,
            v1t.x, v1t.y,
            v2t.x, v2t.y,
            r,
            g,
            b,
            0.1
        );
    }

    ADD_LINE_(v0t.x, v0t.y, 0.0, 0.0, 0.0, 0.0);

    for (size_t j = 0; j < num_vertices; j++) {
        nvVector2 va = vertices[j];
        nvVector2 vat = world_to_screen(example, va);
        vat = normalize_coords(example, vat);

        ADD_LINE_(vat.x, vat.y, r, g, b, 1.0;)
    }

    // The reason we add 2 more extra vertices per object is to
    // basically a transparent line between objects. I currently
    // have no idea how to remove the linked lines in GL_LINE_STRIP
    // drawing mode but I believe this is efficient enough.
    ADD_LINE_(v0t.x, v0t.y, r, g, b, 1.0);
    ADD_LINE_(v0t.x, v0t.y, 0.0, 0.0, 0.0, 0.0);
}

void circle_visitor(
    nvVector2 center,
    nv_float radius,
    struct nvSpace *space,
    nvRigidBody *body,
    nvShape *shape,
    void *user_arg
) {
    ExampleContext *example = (ExampleContext *)user_arg;

    double r, g, b;
    if (body->type == nvRigidBodyType_DYNAMIC) {
        r = example->theme.dynamic_body.r;
        g = example->theme.dynamic_body.g;
        b = example->theme.dynamic_body.b;
    }
    else {
        r = example->theme.static_body.r;
        g = example->theme.static_body.g;
        b = example->theme.static_body.b;
    }

    // User data is not NULL, this is used to color the bodies in example demos
    if (body->user_data) {
        r = 0.349;
        g = 1.0;
        b = 0.705;
    }

    nvVector2 vertices[CIRCLE_VERTICES];
    nvVector2 arm = NV_VECTOR2(radius, 0.0f);

    for (size_t i = 0; i < CIRCLE_VERTICES; i++) {
        vertices[i] = nvVector2_add(center, arm);
        arm = nvVector2_rotate(arm, NV_TAU / (nv_float)CIRCLE_VERTICES);
    }

    nvVector2 v0 = vertices[0];
    nvVector2 v0t = world_to_screen(example, v0);
    v0t = normalize_coords(example, v0t);

    for (size_t j = 0; j < CIRCLE_VERTICES - 2; j++) {
        nvVector2 v1 = vertices[j + 1];
        nvVector2 v2 = vertices[j + 2];

        nvVector2 v1t = world_to_screen(example, v1);
        nvVector2 v2t = world_to_screen(example, v2);

        v1t = normalize_coords(example, v1t);
        v2t = normalize_coords(example, v2t);

        ADD_TRIANGLE_(
            v0t.x, v0t.y,
            v1t.x, v1t.y,
            v2t.x, v2t.y,
            r,
            g,
            b,
            0.1
        );
    }

    ADD_LINE_(v0t.x, v0t.y, 0.0, 0.0, 0.0, 0.0);

    for (size_t j = 0; j < CIRCLE_VERTICES; j++) {
        nvVector2 va = vertices[j];
        nvVector2 vat = world_to_screen(example, va);
        vat = normalize_coords(example, vat);

        ADD_LINE_(vat.x, vat.y, r, g, b, 1.0;)
    }

    ADD_LINE_(v0t.x, v0t.y, r, g, b, 1.0);
    ADD_LINE_(v0t.x, v0t.y, 0.0, 0.0, 0.0, 0.0);
}


int main(int argc, char *argv[]) {
    srand((unsigned int)time(NULL));

    ExampleSettings settings = {
        .window_width = 1280,
        .window_height = 720
    };

    ExampleContext example;
    ExampleContext_apply_settings(&example, settings);

    nvClock clock = nvClock_new();
    example.step = 0;

    example.mouse.left = false;
    example.mouse.right = false;
    example.mouse.middle = false;
    example.camera = nvVector2_zero;
    example.zoom = 10.0;
    example.fullscreen = false;

    example.theme.dynamic_body = (FColor){1.0, 0.75, 0.29, 1.0};
    example.theme.static_body = (FColor){0.78, 0.44, 0.23, 1.0};
    example.theme.distance_constraint = (FColor){0.45, 0.87, 1.0, 1.0};
    example.theme.hinge_constraint = (FColor){0.623, 0.47, 0.98, 1.0},
    example.theme.spline_constraint = (FColor){0.76, 0.949, 0.247, 1.0};
    example.theme.ui_accent = (FColor){0.486, 0.243, 0.968, 1.0};
    example.theme.ui_text = (FColor){1.0, 1.0, 1.0, 1.0};

    if (SDL_Init(SDL_INIT_EVERYTHING) != 0) {
	    fprintf(stderr, "SDL initialization error: %s\n", SDL_GetError());
        exit(EXIT_FAILURE);
	}

    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLEBUFFERS, 1);
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLESAMPLES, 8);

    example.window = SDL_CreateWindow(
        "Nova Examples",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        example.window_width,
        example.window_height,
        SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE | SDL_WINDOW_OPENGL | SDL_WINDOW_ALLOW_HIGHDPI
    );
    if (!example.window) {
        fprintf(stderr, SDL_GetError());
        exit(EXIT_FAILURE);
    }

    // Change the initial dimensions to new maximized dimensiones
    SDL_MaximizeWindow(example.window);
    SDL_GetWindowSizeInPixels(
        example.window, &example.window_width, &example.window_height
    );

    example.gl_ctx = SDL_GL_CreateContext(example.window);
    if (!example.gl_ctx) {
        fprintf(stderr, SDL_GetError());
        exit(EXIT_FAILURE);
    }
    SDL_GL_MakeCurrent(example.window, example.gl_ctx);

    if (!gladLoadGLLoader((GLADloadproc)SDL_GL_GetProcAddress)) {
        fprintf(stderr, "Failed to initialize GLAD.\n");
        exit(EXIT_FAILURE);
    }

    SDL_Surface *window_icon = SDL_LoadBMP("assets/novaicon.bmp");
    SDL_SetWindowIcon(example.window, window_icon);
    SDL_FreeSurface(window_icon);

    setup_ui(&example);

    // Enable VSYNC
    SDL_GL_SetSwapInterval(1);

    const char *vertex_shader_src =
"#version 330 core\n"
"layout (location = 0) in vec2 in_pos;\n"
"layout (location = 1) in vec4 in_color;\n"
"out vec4 v_color;\n"
"void main() {\n"
"    gl_Position = vec4(in_pos.x, in_pos.y, 0.0, 1.0);\n"
"    v_color = in_color;\n"
"}\n";

    const char *fragment_shader_src =
"#version 330 core\n"
"in vec4 v_color;\n"
"out vec4 f_color;\n"
"void main() {\n"
"    f_color = v_color;\n"
"}\n";

    nv_uint32 vertex_shader = nv_load_shader(vertex_shader_src, GL_VERTEX_SHADER);
    nv_uint32 fragment_shader = nv_load_shader(fragment_shader_src, GL_FRAGMENT_SHADER);

    nv_uint32 program = glCreateProgram();
    glAttachShader(program, vertex_shader);
    glAttachShader(program, fragment_shader);
    glLinkProgram(program);
    int success;
    glGetProgramiv(program, GL_LINK_STATUS, &success);
    if(!success) {
        fprintf(stderr, "Shader program linking error.\n");
        exit(EXIT_FAILURE);
    }
    glUseProgram(program);
    glDeleteShader(vertex_shader);
    glDeleteShader(fragment_shader);

    glLineWidth(1.0);
    glEnable(GL_LINE_SMOOTH);

    size_t tri_vertices_size = sizeof(float) * EXAMPLE_MAX_TRI_VERTICES;
    float *tri_vertices = NV_MALLOC(tri_vertices_size);
    size_t tri_vertices_index = 0;

    size_t tri_colors_size = sizeof(float) * EXAMPLE_MAX_TRI_COLORS;
    float *tri_colors = NV_MALLOC(tri_colors_size);
    size_t tri_colors_index = 0;

    size_t line_vertices_size = sizeof(float) * EXAMPLE_MAX_LINE_VERTICES;
    float *line_vertices = NV_MALLOC(line_vertices_size);
    size_t line_vertices_index = 0;

    size_t line_colors_size = sizeof(float) * EXAMPLE_MAX_LINE_COLORS;
    float *line_colors = NV_MALLOC(line_colors_size);
    size_t line_colors_index = 0;

    example.tri_vertices = tri_vertices;
    example.tri_colors = tri_colors;
    example.line_vertices = line_vertices;
    example.line_colors = line_colors;
    example.tri_vertices_index = &tri_vertices_index;
    example.tri_colors_index = &tri_colors_index;
    example.line_vertices_index = &line_vertices_index;
    example.line_colors_index = &line_colors_index;

    nv_uint32 vbos[4]; 
    vbos[0] = nv_create_vbo();
    vbos[1] = nv_create_vbo();
    vbos[2] = nv_create_vbo();
    vbos[3] = nv_create_vbo();

    nv_uint32 vaos[2];
    vaos[0] = nv_create_vao();
    vaos[1] = nv_create_vao();

    nv_uint32 vertex_attr = 0;
    nv_uint32 color_attr = 1;

    glBindVertexArray(vaos[0]);
    size_t vao0_count = 0;
    example.vao0_count = &vao0_count;

    glBindBuffer(GL_ARRAY_BUFFER, vbos[0]);
    glBufferData(GL_ARRAY_BUFFER, tri_vertices_size, tri_vertices, GL_DYNAMIC_DRAW);
    glVertexAttribPointer(vertex_attr, 2, GL_FLOAT, GL_FALSE, 0, (void *)0);
    glEnableVertexAttribArray(vertex_attr);

    glBindBuffer(GL_ARRAY_BUFFER, vbos[1]);
    glBufferData(GL_ARRAY_BUFFER, tri_colors_size, tri_colors, GL_DYNAMIC_DRAW);
    glVertexAttribPointer(color_attr, 4, GL_FLOAT, GL_FALSE, 0, (void *)0);
    glEnableVertexAttribArray(color_attr);

    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(0);

    glBindVertexArray(vaos[1]);
    size_t vao1_count = 0;
    example.vao1_count = &vao1_count;

    glBindBuffer(GL_ARRAY_BUFFER, vbos[2]);
    glBufferData(GL_ARRAY_BUFFER, line_vertices_size, line_vertices, GL_DYNAMIC_DRAW);
    glVertexAttribPointer(vertex_attr, 2, GL_FLOAT, GL_FALSE, 0, (void *)0);
    glEnableVertexAttribArray(vertex_attr);

    glBindBuffer(GL_ARRAY_BUFFER, vbos[3]);
    glBufferData(GL_ARRAY_BUFFER, line_colors_size, line_colors, GL_DYNAMIC_DRAW);
    glVertexAttribPointer(color_attr, 4, GL_FLOAT, GL_FALSE, 0, (void *)0);
    glEnableVertexAttribArray(color_attr);

    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(0);

    nv_bool is_running = true;

    nv_uint64 frame = 0;

    example.space = nvSpace_new();

    #ifdef NV_MPM_EXTENSION
        example.mpm = nvMPMSpace_new(
            (nvAABB){0.0f, 0.0f, 120.0f, 100.0f},
            1.0f,
            50000
        );
        if (!example.mpm) {
            fprintf(stderr, nv_get_error());
            return EXIT_FAILURE;
        }
        example.mpm->gravity.y *= 1.0f;
    #endif

    nv_float mpm_brush_radius = 2.0f;
    int draw_mpm_particles = 1;
    int draw_mpm_bound = 0;
    int draw_mpm_cells = 0;

    nvSpace_set_geometry_visitor_callbacks(example.space, polygon_visitor, circle_visitor);

    int space_paused = 0;
    nv_bool space_one_step = false;
    nv_float space_hertz = 60.0f;
    nv_bool space_profile = false;

    // UI settings
    int draw_ui = 1;
    int show_bytes = 0;
    int draw_shapes = 1;
    int draw_contacts = 0;
    int draw_aabbs = 0;
    int draw_constraints = 1;
    int draw_positions = 0;
    int draw_velocities = 0;
    int draw_broadphase = 0;
    int draw_normal_impulses = 0;
    int draw_friction_impulses = 0;

    nv_bool raycast = false;
    double raycast_profiler = 0.0;

    nvPrecisionTimer render_timer;
    double render_time = 0.0;
    double old_render_time = 0.0;

    int gl_major;
    int gl_minor;
    int gl_profile_mask;
    SDL_GL_GetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, &gl_major);
    SDL_GL_GetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, &gl_minor);
    SDL_GL_GetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, &gl_profile_mask);

    char *gl_profile_mask_str;
    switch (gl_profile_mask) {
        case (SDL_GL_CONTEXT_PROFILE_CORE):
            gl_profile_mask_str = "Core";
            break;

        case (SDL_GL_CONTEXT_PROFILE_COMPATIBILITY):
            gl_profile_mask_str = "Compatibility";
            break;

        case (SDL_GL_CONTEXT_PROFILE_ES):
            gl_profile_mask_str = "ES";
            break;
    }

    printf(
        "Nova Physics %s\n"
        "SDL          %d.%d.%d\n"
        "OpenGL       %d.%d %s\n"
        "\n"
        "nv_float size: %llu bytes\n"
        "\n"
        "Vendor: %s\n"
        "Renderer: %s\n"
        "\n",
        nv_get_version(), SDL_MAJOR_VERSION, SDL_MINOR_VERSION, SDL_PATCHLEVEL,
        gl_major, gl_minor, gl_profile_mask_str,
        (unsigned long long)sizeof(nv_float),
        glGetString(GL_VENDOR), glGetString(GL_RENDERER)
    );

    // Register all example demos

    // General demos
    ExampleEntry_register("Stack", Stack_setup, Stack_update);
    ExampleEntry_register("Compound", Compound_setup, Compound_update);
    ExampleEntry_register("Pyramid", Pyramid_setup, Pyramid_update);
    ExampleEntry_register("Rocks", Rocks_setup, Rocks_update);
    ExampleEntry_register("Soft Bodies", SoftBody_setup, SoftBody_update);
    ExampleEntry_register("Tiles", Tiles_setup, Tiles_update);

    // Constraint demos
    ExampleEntry_register("Distance Constraint", DistanceConstraint_setup, DistanceConstraint_update);
    ExampleEntry_register("Hinge Constraint", HingeConstraint_setup, HingeConstraint_update);
    ExampleEntry_register("Spline Constraint", SplineConstraint_setup, SplineConstraint_update);

    // Event demos
    ExampleEntry_register("Solver Events", SolverEvents_setup, SolverEvents_update);
    ExampleEntry_register("One Way Platform", OneWayPlatform_setup, OneWayPlatform_update);
    ExampleEntry_register("Removal", ContactRemoval_setup, ContactRemoval_update);

    // Material demos
    ExampleEntry_register("Bouncing", Bouncing_setup, Bouncing_update);
    ExampleEntry_register("Friction", Friction_setup, Friction_update);
    ExampleEntry_register("Density", Density_setup, Density_update);
    ExampleEntry_register("Damping", Damping_setup, Damping_update);
    ExampleEntry_register("Topdown Friction", TopdownFriction_setup, TopdownFriction_update);

    // Query & Casts demos
    ExampleEntry_register("Point Query", QueryPoint_setup, QueryPoint_update);
    ExampleEntry_register("AABB Query", QueryAABB_setup, QueryAABB_update);
    ExampleEntry_register("Raycast", Raycast_setup, Raycast_update);

    // Stress testing demos
    ExampleEntry_register("Create & Destory", CreateDestroy_setup, CreateDestroy_update);
    ExampleEntry_register("Spring Grid", SpringGrid_setup, SpringGrid_update);
    ExampleEntry_register("Shape Pit", ShapePit_setup, ShapePit_update);
    ExampleEntry_register("Compounds", Compounds_setup, Compounds_update);
    ExampleEntry_register("Far World", FarWorld_setup, FarWorld_update);

    // MPM extension demos
    ExampleEntry_register("Paddle", MPMPaddle_setup, MPMPaddle_update);
    ExampleEntry_register("U-Tube", MPMUTube_setup, MPMUTube_update);
    ExampleEntry_register("Elastic Rod", MPMElasticRod_setup, MPMElasticRod_update);

    current_example = 2;

    // TODO: OH MY GOD PLEASE FIND A MORE ELEGANT SOLUTION
    int row_i = 0;
    int row0[] = {row_i++, row_i++, row_i++, row_i++, row_i++, row_i++};
    int row1[] = {row_i++, row_i++, row_i++};
    int row2[] = {row_i++, row_i++, row_i++};
    int row3[] = {row_i++, row_i++, row_i++, row_i++, row_i++};
    int row4[] = {row_i++, row_i++, row_i++};
    int row5[] = {row_i++, row_i++, row_i++, row_i++, row_i++};
    int row6[] = {row_i++, row_i++, row_i++};

    #define CATEGORIES 7
    int *categories[CATEGORIES];
    size_t row_sizes[CATEGORIES] = {
        sizeof(row0) / sizeof(int),
        sizeof(row1) / sizeof(int),
        sizeof(row2) / sizeof(int),
        sizeof(row3) / sizeof(int),
        sizeof(row4) / sizeof(int),
        sizeof(row5) / sizeof(int),
        sizeof(row6) / sizeof(int)
    };
    size_t demo_rows = CATEGORIES;
    categories[0] = row0;
    categories[1] = row1;
    categories[2] = row2;
    categories[3] = row3;
    categories[4] = row4;
    categories[5] = row5;
    categories[6] = row6;
    char *category_names[CATEGORIES] = {
        "General",
        "Constraints",
        "Events",
        "Material",
        "Query & Casts",
        "Stress Testing",
        "MPM Extension"
    };

    example_entries[current_example].setup(&example);

    example.mouse_cons = NULL;
    nvDistanceConstraintInitializer mouse_cons_init = nvDistanceConstraintInitializer_default;
    mouse_cons_init.length = 0.05f;
    mouse_cons_init.soft = true;
    mouse_cons_init.hertz = 3.0f;
    mouse_cons_init.damping = 1.0f;

    nvProfilerGraph prof_graph = {0};
    bool draw_profiler_graph = false;

    nvRigidBody *selection = NULL;

    nv_uint128 last_state_hash = nv_uint128_zero;

    while (is_running) {
        nvClock_tick(&clock, 60);

        old_render_time = render_time;
        render_time = 0.0;

        SDL_GetMouseState(&example.mouse.x, &example.mouse.y);
        example.before_zoom = screen_to_world(&example, NV_VECTOR2((nv_float)example.mouse.x, (nv_float)example.mouse.y));

        SDL_Event event;
        nk_input_begin(example.ui_ctx);
        while (SDL_PollEvent(&event) != 0) {
            if (event.type == SDL_QUIT) {
                is_running = false;
            }

            else if (event.type == SDL_MOUSEBUTTONDOWN) {
                if (event.button.button == SDL_BUTTON_LEFT) {
                    example.mouse.left = true;

                    nvRefArray *queries = nvSpace_query_point(
                        example.space,
                        example.before_zoom,
                        nvCollisionFilter_default,
                        false
                    );

                    if (queries->size > 0) {
                        nvRigidBody *selected = queries->data[0];
                        nvVector2 anchor = nvVector2_rotate(
                            nvVector2_sub(example.before_zoom, nvRigidBody_get_position(selected)),
                            -nvRigidBody_get_angle(selected)
                        );
                        mouse_cons_init.a = selected;
                        mouse_cons_init.b = NULL;
                        mouse_cons_init.anchor_a = nvVector2_add(anchor, NV_VECTOR2(0.0f, 0.01f));
                        mouse_cons_init.anchor_b = example.before_zoom;
                        example.mouse_cons = nvDistanceConstraint_new(mouse_cons_init);
                        nvSpace_add_constraint(example.space, example.mouse_cons);
                    }

                    nvRefArray_free(queries);
                }

                else if (event.button.button == SDL_BUTTON_MIDDLE) {
                    example.mouse.middle = true;
                    example.pan_start = NV_VECTOR2((nv_float)example.mouse.x, (nv_float)example.mouse.y);
                }

                else if (event.button.button == SDL_BUTTON_RIGHT) {
                    example.mouse.right = true;

                    nvRefArray *queries = nvSpace_query_point(
                        example.space,
                        example.before_zoom,
                        nvCollisionFilter_default,
                        false
                    );

                    if (queries->size > 0) {
                        selection = queries->data[0];
                    }
                    else {
                        selection = NULL;
                    }

                    nvRefArray_free(queries);
                }
            }

            else if (event.type == SDL_MOUSEBUTTONUP) {
                if (event.button.button == SDL_BUTTON_LEFT) {
                    example.mouse.left = false;

                    if (example.mouse_cons) {
                        nvSpace_remove_constraint(example.space, example.mouse_cons);
                        nvConstraint_free(example.mouse_cons);
                        example.mouse_cons = NULL;
                    }
                }

                else if (event.button.button == SDL_BUTTON_MIDDLE) {
                    example.mouse.middle = false;
                }

                else if (event.button.button == SDL_BUTTON_RIGHT) {
                    example.mouse.right = false;
                }
            }

            else if (event.type == SDL_MOUSEWHEEL) {
                if (event.wheel.y > 0) {
                    example.zoom *= 1 + ZOOM_SCALE;
                }

                else if (event.wheel.y < 0) {
                    example.zoom *= 1 - ZOOM_SCALE;
                }
            }

            else if (
                event.type == SDL_WINDOWEVENT &&
                event.window.event == SDL_WINDOWEVENT_RESIZED
            ) {
                example.window_width = event.window.data1;
                example.window_height = event.window.data2;
            }

            else if (event.type == SDL_KEYDOWN) {
                if (event.key.keysym.scancode == SDL_SCANCODE_ESCAPE) {
                    is_running = false;
                }

                else if (
                    event.key.keysym.scancode == SDL_SCANCODE_Q &&
                    event.key.keysym.mod == KMOD_LCTRL
                ) {
                    is_running = false;
                }

                else if (event.key.keysym.scancode == SDL_SCANCODE_U) {
                    draw_ui = !draw_ui;
                }

                else if (event.key.keysym.scancode == SDL_SCANCODE_P) {
                    space_paused = !space_paused;
                }

                else if (event.key.keysym.scancode == SDL_SCANCODE_O) {
                    space_one_step = true;
                }

                else if (event.key.keysym.scancode == SDL_SCANCODE_DELETE) {
                    if (selection) {
                        nvSpace_remove_rigidbody(example.space, selection, true);
                        selection = NULL;
                        example.mouse_cons = NULL;
                    }
                }

                else if (event.key.keysym.scancode == SDL_SCANCODE_RETURN && event.key.keysym.mod == KMOD_LALT) {
                    example.fullscreen = !example.fullscreen;
                    if (example.fullscreen) {
                        SDL_SetWindowFullscreen(example.window, SDL_WINDOW_FULLSCREEN_DESKTOP);
                    }
                    else {
                        SDL_SetWindowFullscreen(example.window, 0);
                    }
                }

                else if (event.key.keysym.scancode == SDL_SCANCODE_F1) {
                    nvRigidBody *body;
                    size_t body_iter = 0;
                    while (nvSpace_iter_bodies(example.space, &body, &body_iter)) {
                        if (body->type == nvRigidBodyType_STATIC) continue;

                        nvVector2 pos = nvRigidBody_get_position(body);
                        pos.x += frand(-5.0f, 5.0f);
                        pos.y += frand(-5.0f, 5.0f);
                        nvRigidBody_set_position(body, pos);
                    }
                }

                else if (event.key.keysym.scancode == SDL_SCANCODE_F2) {
                    for (int i = 0; i < 10; i++) {
                        nvRigidBodyInitializer f2init = nvRigidBodyInitializer_default;
                        f2init.type = nvRigidBodyType_DYNAMIC;
                        f2init.position = example.before_zoom;
                        f2init.position = nvVector2_add(f2init.position, NV_VECTOR2(frand(-2.5f, 2.5f), frand(-2.5f, 2.5f)));
                        nvRigidBody *f2box = nvRigidBody_new(f2init);

                        nvShape *f2box_shape = nvNGonShape_new((i % 3 + 3), 0.7f, nvVector2_zero);
                        nvRigidBody_add_shape(f2box, f2box_shape);

                        nvSpace_add_rigidbody(example.space, f2box);
                    }
                }

                else if (event.key.keysym.scancode == SDL_SCANCODE_F3) {
                    nvRigidBodyInitializer f2init = nvRigidBodyInitializer_default;
                    f2init.type = nvRigidBodyType_DYNAMIC;
                    f2init.position = example.before_zoom;
                    f2init.material.density = 1.0f;
                    nvRigidBody *f2box = nvRigidBody_new(f2init);

                    nvShape *f2box_shape = nvCircleShape_new(nvVector2_zero, 5.0f);
                    nvRigidBody_add_shape(f2box, f2box_shape);

                    nvSpace_add_rigidbody(example.space, f2box);
                }

                else if (event.key.keysym.scancode == SDL_SCANCODE_F4) {
                    create_circle_softbody(&example, example.before_zoom, 12, 2.5f, 0.6f);
                }

                else if (event.key.keysym.scancode == SDL_SCANCODE_F5) {
                    raycast = !raycast;
                }

                else if (event.key.keysym.scancode == SDL_SCANCODE_F12) {
                    draw_profiler_graph = !draw_profiler_graph;
                }
            }

            nk_sdl_handle_event(&event);
        }
        nk_sdl_handle_grab();
        nk_input_end(example.ui_ctx);

        example.after_zoom = screen_to_world(&example, NV_VECTOR2((nv_float)example.mouse.x, (nv_float)example.mouse.y));

        if (example.mouse.middle) {
            example.camera = nvVector2_sub(example.camera, nvVector2_div(nvVector2_sub(NV_VECTOR2((nv_float)example.mouse.x, (nv_float)example.mouse.y), example.pan_start), example.zoom));
            example.pan_start = NV_VECTOR2((nv_float)example.mouse.x, (nv_float)example.mouse.y);
        }
        example.camera = nvVector2_add(example.camera, nvVector2_sub(example.before_zoom, example.after_zoom));

        if (example.mouse_cons) {
            nvDistanceConstraint_set_anchor_b(example.mouse_cons, example.before_zoom);

            // Damp the velocity of the grabbed body aggressively
            nvRigidBody *a = nvDistanceConstraint_get_body_a(example.mouse_cons);
            if (a) {
                nvVector2 v = nvRigidBody_get_linear_velocity(a);
                nvRigidBody_set_linear_velocity(a, nvVector2_mul(v, 0.92f));
            }
        }

        if (draw_ui) {
        if (nk_begin(example.ui_ctx, "Simulation", nk_rect(0.0f, 0.0f, 300.0f, (float)example.window_height), NK_WINDOW_TITLE)) {
            char display_buf[16];
            const float ratio[] = {0.40f, 0.47f, 0.13f};

            if (nk_tree_push(example.ui_ctx, NK_TREE_TAB, "Space Settings", NK_MAXIMIZED)) {
                nvSpaceSettings *settings = &example.space->settings;
                {
                    nk_layout_row(example.ui_ctx, NK_DYNAMIC, 16, 3, ratio);

                    nk_label(example.ui_ctx, "Gravity", NK_TEXT_LEFT);

                    nk_slider_float(example.ui_ctx, 0.0f, (float *)&example.space->gravity.y, 50.0f, 0.005f);
                    
                    sprintf(display_buf, "%3.2f", example.space->gravity.y);
                    nk_label(example.ui_ctx, display_buf, NK_TEXT_LEFT);
                }
                {
                    nk_layout_row(example.ui_ctx, NK_DYNAMIC, 16, 3, ratio);

                    nk_label(example.ui_ctx, "Baumgarte", NK_TEXT_LEFT);

                    nk_slider_float(example.ui_ctx, 0.0f, (float *)&settings->baumgarte, 1.0f, 0.005f);
                    
                    sprintf(display_buf, "%3.2f", settings->baumgarte);
                    nk_label(example.ui_ctx, display_buf, NK_TEXT_LEFT);
                }
                {
                    nk_layout_row(example.ui_ctx, NK_DYNAMIC, 16, 3, ratio);

                    nk_label(example.ui_ctx, "Velocity Iters", NK_TEXT_LEFT);

                    nk_slider_int(example.ui_ctx, 0, (int *)&settings->velocity_iterations, 30, 1);
                    
                    sprintf(display_buf, "%u", settings->velocity_iterations);
                    nk_label(example.ui_ctx, display_buf, NK_TEXT_LEFT);
                }
                {
                    nk_layout_row(example.ui_ctx, NK_DYNAMIC, 16, 3, ratio);

                    nk_label(example.ui_ctx, "Hertz", NK_TEXT_LEFT);

                    if (nk_slider_float(example.ui_ctx, 7.5f, (float *)&space_hertz, 180.0f, 0.005f)) {
                        nvSpace_get_settings(example.space)->dt = 1.0f / space_hertz;
                    }
                    
                    sprintf(display_buf, "%f", space_hertz);
                    nk_label(example.ui_ctx, display_buf, NK_TEXT_LEFT);
                }
                {
                    nk_layout_row(example.ui_ctx, NK_DYNAMIC, 16, 3, ratio);

                    nk_label(example.ui_ctx, "Substeps", NK_TEXT_LEFT);

                    nk_slider_int(example.ui_ctx, 1, (int *)&settings->substeps, 5, 1);
                    
                    sprintf(display_buf, "%u", settings->substeps);
                    nk_label(example.ui_ctx, display_buf, NK_TEXT_LEFT);
                }

                nk_layout_row_dynamic(example.ui_ctx, 20, 1);
                nk_checkbox_label(example.ui_ctx, "Warmstarting", &settings->warmstarting);

                nk_layout_row_dynamic(example.ui_ctx, 20, 1);
                nk_checkbox_label(example.ui_ctx, "Determinism", &settings->determinism);

                nk_layout_row_static(example.ui_ctx, 25, 120, 1);
                nk_checkbox_label(example.ui_ctx, "Paused", &space_paused);

                nk_layout_row_dynamic(example.ui_ctx, 25, 1);
                if (nk_button_label(example.ui_ctx, "One Step")) {
                    space_one_step = true;
                }

                char last_space_hash_buf[64];

                sprintf(last_space_hash_buf, "State Hash:");
                nk_layout_row_dynamic(example.ui_ctx, 20, 1);
                nk_label(example.ui_ctx, last_space_hash_buf, NK_TEXT_LEFT);

                sprintf(last_space_hash_buf, "%016llX%016llX", last_state_hash.high, last_state_hash.low);
                //nk_layout_row_dynamic(example.ui_ctx, 18, 2);
                const float ratio[] = {0.04f, 1.0f - 0.04f};
                nk_layout_row(example.ui_ctx, NK_DYNAMIC, 18, 2, ratio); 
                nk_label_colored(example.ui_ctx, "0x", NK_TEXT_LEFT, (struct nk_color){172, 162, 184, 255});
                nk_label(example.ui_ctx, last_space_hash_buf, NK_TEXT_LEFT);

                nk_layout_row_dynamic(example.ui_ctx, 25, 1);
                if (nk_button_label(example.ui_ctx, "Get State Hash")) {
                    last_state_hash = nvSpace_get_state_hash(example.space);
                    printf("State hash: 0x%016llX%016llX\n", last_state_hash.high, last_state_hash.low);
                }

                nk_layout_row_dynamic(example.ui_ctx, 8, 1);
                nk_spacer(example.ui_ctx);

                nk_tree_pop(example.ui_ctx);
            }

            if (nk_tree_push(example.ui_ctx, NK_TREE_TAB, "Drawing", NK_MINIMIZED)) {
                nk_layout_row_dynamic(example.ui_ctx, 16, 1);

                nk_checkbox_label(example.ui_ctx, "Shapes", &draw_shapes);
                nk_checkbox_label(example.ui_ctx, "AABBs", &draw_aabbs);
                nk_checkbox_label(example.ui_ctx, "Broadphase", &draw_broadphase);
                nk_checkbox_label(example.ui_ctx, "Contacts", &draw_contacts);
                nk_checkbox_label(example.ui_ctx, "Constraints", &draw_constraints);
                nk_checkbox_label(example.ui_ctx, "Positions", &draw_positions);
                nk_checkbox_label(example.ui_ctx, "Velocities", &draw_velocities);
                nk_checkbox_label(example.ui_ctx, "Normal impulses", &draw_normal_impulses);
                nk_checkbox_label(example.ui_ctx, "Friction impulses", &draw_friction_impulses);

                nk_layout_row_dynamic(example.ui_ctx, 8, 1);
                nk_spacer(example.ui_ctx);

                nk_tree_pop(example.ui_ctx);
            }

            if (nk_tree_push(example.ui_ctx, NK_TREE_TAB, "Demos", NK_MINIMIZED)) {
                for (size_t row = 0; row < demo_rows; row++) {
                    char *title = category_names[row];

                    if (nk_tree_push_id(example.ui_ctx, NK_TREE_TAB, title, NK_MINIMIZED, row)) {
                        size_t row_size = row_sizes[row];
                        for (size_t demo_i = 0; demo_i < row_size; demo_i++) {
                            size_t demo = categories[row][demo_i];
                            nk_layout_row_dynamic(example.ui_ctx, 22, 1);
                            if (nk_button_label(example.ui_ctx, example_entries[demo].name)) {
                                current_example = demo;

                                ExampleContext_reset(&example);
                                selection = NULL;
                            }
                        }

                        nk_layout_row_dynamic(example.ui_ctx, 8, 1);
                        nk_spacer(example.ui_ctx);

                        nk_tree_pop(example.ui_ctx);
                    }
                }

                nk_tree_pop(example.ui_ctx);
            }

            if (nk_tree_push(example.ui_ctx, NK_TREE_TAB, "Controls", NK_MINIMIZED)) {
                nk_layout_row_dynamic(example.ui_ctx, 16, 1);
  
                nk_label(example.ui_ctx, "[LMB] to drag objects.", NK_TEXT_LEFT);
                nk_label(example.ui_ctx, "[RMB] to select objects.", NK_TEXT_LEFT);
                nk_label(example.ui_ctx, "[MWHEEL] to move & zoom camera.", NK_TEXT_LEFT);
                nk_label(example.ui_ctx, "[ESC] to exit.", NK_TEXT_LEFT);
                nk_label(example.ui_ctx, "[P] to pause simulation.", NK_TEXT_LEFT);
                nk_label(example.ui_ctx, "[O] to step simulation (when paused).", NK_TEXT_LEFT);
                nk_label(example.ui_ctx, "[U] to toggle UI.", NK_TEXT_LEFT);
                nk_label(example.ui_ctx, "[ALT+ENTER] to toggle fullscreen.", NK_TEXT_LEFT);
                nk_label(example.ui_ctx, "[DEL] to remove selected bodies.", NK_TEXT_LEFT);
                nk_label(example.ui_ctx, "[F1] to teleport everything randomly.", NK_TEXT_LEFT);
                nk_label(example.ui_ctx, "[F2] to spam random shapes.", NK_TEXT_LEFT);
                nk_label(example.ui_ctx, "[F3] to spawn a ball.", NK_TEXT_LEFT);
                nk_label(example.ui_ctx, "[F4] to spawn a soft-body.", NK_TEXT_LEFT);
                nk_label(example.ui_ctx, "[F5] to cast a ray.", NK_TEXT_LEFT);
                nk_label(example.ui_ctx, "[F12] to toggle profiler graph.", NK_TEXT_LEFT);

                nk_tree_pop(example.ui_ctx);
            }

            #ifdef NV_MPM_EXTENSION
                if (nk_tree_push(example.ui_ctx, NK_TREE_TAB, "MPM Extension", NK_MINIMIZED)) {
                    nvSpaceSettings *settings = &example.space->settings;
                    {
                        nk_layout_row(example.ui_ctx, NK_DYNAMIC, 16, 3, ratio);

                        nk_label(example.ui_ctx, "Gravity", NK_TEXT_LEFT);

                        nk_slider_float(example.ui_ctx, 0.0f, (float *)&example.mpm->gravity.y, 50.0f, 0.005f);
                        
                        sprintf(display_buf, "%3.2f", example.mpm->gravity.y);
                        nk_label(example.ui_ctx, display_buf, NK_TEXT_LEFT);
                    }

                    nk_layout_row_dynamic(example.ui_ctx, 16, 1);

                    nk_checkbox_label(example.ui_ctx, "Draw Particles", &draw_mpm_particles);
                    nk_checkbox_label(example.ui_ctx, "Draw Grid Bounds", &draw_mpm_bound);
                    nk_checkbox_label(example.ui_ctx, "Draw Grid Cells", &draw_mpm_cells);

                    nk_layout_row_dynamic(example.ui_ctx, 8, 1);
                    nk_spacer(example.ui_ctx);

                    char text_buf[64];

                    sprintf(text_buf, "Cell Size: %.2f", example.mpm->cell_size);
                    nk_layout_row_dynamic(example.ui_ctx, 20, 1);
                    nk_label(example.ui_ctx, text_buf, NK_TEXT_LEFT);

                    sprintf(text_buf, "Cells: %llux%llu", (unsigned long long)example.mpm->grid_width, (unsigned long long)example.mpm->grid_height);
                    nk_layout_row_dynamic(example.ui_ctx, 20, 1);
                    nk_label(example.ui_ctx, text_buf, NK_TEXT_LEFT);

                    sprintf(text_buf, "Particles: %llu", (unsigned long long)example.mpm->n_particles);
                    nk_layout_row_dynamic(example.ui_ctx, 20, 1);
                    nk_label(example.ui_ctx, text_buf, NK_TEXT_LEFT);

                    size_t memory_b = nvMPMSpace_total_memory_used(example.mpm);
                    double memory_mb = (double)memory_b / 1024.0 / 1024.0;
                    sprintf(text_buf, "Memory: %.2f MB", memory_mb);
                    nk_layout_row_dynamic(example.ui_ctx, 20, 1);
                    nk_label(example.ui_ctx, text_buf, NK_TEXT_LEFT);

                    nk_layout_row_dynamic(example.ui_ctx, 4, 1);
                    nk_spacer(example.ui_ctx);

                    if (nk_tree_push(example.ui_ctx, NK_TREE_TAB, "Profiler", NK_MINIMIZED)) {
                        nk_layout_row_dynamic(example.ui_ctx, 16, 1);

                        sprintf(text_buf, "Step: %.3fms", (example.mpm->profiler.step) * 1000.0);
                        nk_label(example.ui_ctx, text_buf, NK_TEXT_LEFT);

                        sprintf(text_buf, "P2G Scatter: %.3fms", (example.mpm->profiler.p2g_scatter) * 1000.0);
                        nk_label(example.ui_ctx, text_buf, NK_TEXT_LEFT);

                        sprintf(text_buf, "P2G Material: %.3fms", (example.mpm->profiler.p2g_material) * 1000.0);
                        nk_label(example.ui_ctx, text_buf, NK_TEXT_LEFT);

                        sprintf(text_buf, "Grid Velocity: %.3fms", (example.mpm->profiler.grid_velocity) * 1000.0);
                        nk_label(example.ui_ctx, text_buf, NK_TEXT_LEFT);

                        sprintf(text_buf, "Two-way Coupling: %.3fms", (example.mpm->profiler.two_way_coupling) * 1000.0);
                        nk_label(example.ui_ctx, text_buf, NK_TEXT_LEFT);

                        sprintf(text_buf, "G2P: %.3fms", (example.mpm->profiler.g2p) * 1000.0);
                        nk_label(example.ui_ctx, text_buf, NK_TEXT_LEFT);

                        nk_tree_pop(example.ui_ctx);
                    }

                    nk_tree_pop(example.ui_ctx);
                }
            #endif
        }
        nk_end(example.ui_ctx);

        if (
            nk_begin(
                example.ui_ctx,
                "Statistics",
                nk_rect((float)example.window_width - 250.0f, 0.0f, 250.0f, 400.0f),
                NK_WINDOW_TITLE | NK_WINDOW_MINIMIZABLE
            )
        ) {
            nk_layout_row_dynamic(example.ui_ctx, 23, 1);
            if (nk_button_label(example.ui_ctx, "Toggle Profiler Graph")) {
                draw_profiler_graph = !draw_profiler_graph;
            }

            nk_layout_row_dynamic(example.ui_ctx, 8, 1);
            nk_spacer(example.ui_ctx);

            char fmt_buffer[32];

            if (nk_tree_push(example.ui_ctx, NK_TREE_TAB, "Overview", NK_MAXIMIZED)) {
                nk_layout_row_dynamic(example.ui_ctx, 16, 1);

                sprintf(fmt_buffer, "FPS: %.1f", nvClock_get_fps(&clock));
                nk_label(example.ui_ctx, fmt_buffer, NK_TEXT_LEFT);

                sprintf(fmt_buffer, "Physics: %.3fms", (example.space->profiler.step + raycast_profiler) * 1000.0);
                nk_label(example.ui_ctx, fmt_buffer, NK_TEXT_LEFT);

                sprintf(fmt_buffer, "Render: %.3fms", old_render_time);
                nk_label(example.ui_ctx, fmt_buffer, NK_TEXT_LEFT);

                sprintf(fmt_buffer, "Physics Frame: %llu", (unsigned long long)example.step);
                nk_label(example.ui_ctx, fmt_buffer, NK_TEXT_LEFT);

                nk_tree_pop(example.ui_ctx);
            }

            if (nk_tree_push(example.ui_ctx, NK_TREE_TAB, "Memory", NK_MINIMIZED)) {
                nk_layout_row_dynamic(example.ui_ctx, 16, 1);

                size_t process_mem = get_current_memory_usage();
                sprintf(fmt_buffer, "Process: %1.f MB", (double)process_mem / 1048576.0);
                nk_label(example.ui_ctx, fmt_buffer, NK_TEXT_LEFT);

                nk_checkbox_label(example.ui_ctx, "Show in bytes", &show_bytes);
                char *unit;
                if (show_bytes) unit = "B";
                else unit = "KB";

                double unit_size;
                if (show_bytes) unit_size = 1.0;
                else unit_size = 1024.0;

                size_t num_shapes = 0;

                size_t bodies_bytes = nvRefArray_total_memory_used(example.space->bodies);
                nvRigidBody *body;
                size_t body_iter = 0;
                while (nvSpace_iter_bodies(example.space, &body, &body_iter)) {
                    bodies_bytes += sizeof(nvRigidBody);
                    bodies_bytes += nvRefArray_total_memory_used(body->shapes);
                    num_shapes += body->shapes->size;
                }
                double bodies_s = (double)(bodies_bytes) / unit_size;

                size_t shapes_bytes = num_shapes * sizeof(nvShape);
                double shapes_s = (double)(shapes_bytes) / unit_size;

                size_t cons_bytes = nvRefArray_total_memory_used(example.space->constraints);
                nvConstraint *cons;
                size_t cons_iter = 0;
                while (nvSpace_iter_constraints(example.space, &cons, &cons_iter)) {
                    cons_bytes += sizeof(nvConstraint);

                    switch (cons->type) {
                        case nvConstraintType_DISTANCE:
                            cons_bytes += sizeof(nvDistanceConstraint);
                            break;

                        case nvConstraintType_HINGE:
                            cons_bytes += sizeof(nvHingeConstraint);
                            break;

                        case nvConstraintType_SPLINE:
                            cons_bytes += sizeof(nvSplineConstraint);
                            break;
                    }
                }
                double cons_s = (double)(cons_bytes) / unit_size;

                size_t contacts_bytes = nvHashMap_total_memory_used(example.space->contacts);
                double contacts_s = (double)(contacts_bytes) / unit_size;

                size_t pairs_bytes = nvArray_total_memory_used(example.space->broadphase_pairs);
                double pairs_s = (double)(pairs_bytes) / unit_size;

                size_t bvh_bytes = 0;
                bvh_bytes += nvRefArray_total_memory_used(example.space->bvh_traversed);
                bvh_bytes += sizeof(nvBVHNode) * example.space->bvh_context.node_max;
                bvh_bytes += sizeof(size_t) * example.space->bodies->size; // children indices
                double bvh_s = (double)(bvh_bytes) / unit_size;

                size_t space_bytes = nvSpace_total_memory_used(example.space);
                double space_s = (double)space_bytes / unit_size;

                if (!show_bytes && space_s > 1024.0) {
                    space_s /= 1024.0;
                    unit = "MB";
                }
                sprintf(fmt_buffer, "Space: %.1f %s", space_s, unit);
                nk_label(example.ui_ctx, fmt_buffer, NK_TEXT_LEFT);
                unit = "KB";

                if (!show_bytes && bodies_s > 1024.0) {
                    bodies_s /= 1024.0;
                    unit = "MB";
                }
                sprintf(fmt_buffer, "Bodies: %llu (%.1f %s)", (unsigned long long)(example.space->bodies->size), bodies_s, unit);
                nk_label(example.ui_ctx, fmt_buffer, NK_TEXT_LEFT);
                unit = "KB";

                if (!show_bytes && shapes_s > 1024.0) {
                    shapes_s /= 1024.0;
                    unit = "MB";
                }
                sprintf(fmt_buffer, "Shapes: %llu (%.1f %s)", (unsigned long long)num_shapes, shapes_s, unit);
                nk_label(example.ui_ctx, fmt_buffer, NK_TEXT_LEFT);
                unit = "KB";

                if (!show_bytes && cons_s > 1024.0) {
                    cons_s /= 1024.0;
                    unit = "MB";
                }
                sprintf(fmt_buffer, "Constraints: %llu (%.1f %s)", (unsigned long long)(example.space->constraints->size), cons_s, unit);
                nk_label(example.ui_ctx, fmt_buffer, NK_TEXT_LEFT);
                unit = "KB";

                if (!show_bytes && pairs_s > 1024.0) {
                    pairs_s /= 1024.0;
                    unit = "MB";
                }
                unsigned long long pairs_n = example.space->broadphase_pairs->capacity;
                sprintf(fmt_buffer, "Pairs: %llu/%llu (%.1f %s)", (unsigned long long)(example.space->broadphase_pairs->size), pairs_n, pairs_s, unit);
                nk_label(example.ui_ctx, fmt_buffer, NK_TEXT_LEFT);
                unit = "KB";

                if (!show_bytes && contacts_s > 1024.0) {
                    contacts_s /= 1024.0;
                    unit = "MB";
                }
                sprintf(
                    fmt_buffer,
                    "Contacts: %llu/%llu (%.1f %s)",
                    (unsigned long long)(example.space->contacts->size),
                    (unsigned long long)(example.space->contacts->capacity),
                    contacts_s,
                    unit
                );
                nk_label(example.ui_ctx, fmt_buffer, NK_TEXT_LEFT);
                unit = "KB";

                if (!show_bytes && bvh_s > 1024.0) {
                    bvh_s /= 1024.0;
                    unit = "MB";
                }
                sprintf(
                    fmt_buffer,
                    "BVH: %llu/%llu (%.1f %s)",
                    (unsigned long long)(nvBVHNode_size(&example.space->bvh_context, example.space->bvh)),
                    (unsigned long long)(example.space->bvh_context.node_max), bvh_s, unit
                );
                nk_label(example.ui_ctx, fmt_buffer, NK_TEXT_LEFT);

                nk_tree_pop(example.ui_ctx);
            }
        }
        nk_end(example.ui_ctx);

        if (selection) {
            nvAABB aabb = nvRigidBody_get_aabb(selection);
            nvVector2 pos = world_to_screen(&example, NV_VECTOR2(aabb.max_x, aabb.max_y));

            char fmt_buf[64];

            if (
                nk_begin(
                    example.ui_ctx,
                    "Body Properties",
                    nk_rect(pos.x + 10.0f, pos.y + 10.0f, 300.0f, 350.0f),
                    NK_WINDOW_TITLE
                )
            ) {
                nk_layout_row_dynamic(example.ui_ctx, 16, 1);

                sprintf(fmt_buf, "Address: 0x%llX", (unsigned long long)selection);
                nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                sprintf(fmt_buf, "ID: %u", nvRigidBody_get_id(selection));
                nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                nk_layout_row_dynamic(example.ui_ctx, 1, 1);
                nk_spacing(example.ui_ctx, 1);
                nk_layout_row_dynamic(example.ui_ctx, 16, 1);

                nvVector2 position = nvRigidBody_get_position(selection);
                sprintf(fmt_buf, "Position: %.3f, %.3f", position.x, position.y);
                nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                nv_float angle = nvRigidBody_get_angle(selection);
                sprintf(fmt_buf, "Angle: %.3f", angle);
                nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                nvVector2 linear_velocity = nvRigidBody_get_linear_velocity(selection);
                sprintf(fmt_buf, "Linear Velocity: %.3f, %.3f", linear_velocity.x, linear_velocity.y);
                nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                nv_float angular_velocity = nvRigidBody_get_angular_velocity(selection);
                sprintf(fmt_buf, "Angular Velocity: %.3f", angular_velocity);
                nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                nk_layout_row_dynamic(example.ui_ctx, 1, 1);
                nk_spacing(example.ui_ctx, 1);
                nk_layout_row_dynamic(example.ui_ctx, 16, 2);

                nv_float mass = nvRigidBody_get_mass(selection);
                sprintf(fmt_buf, "Mass: %.3f", mass);
                nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                nv_float invmass = selection->invmass;
                sprintf(fmt_buf, "Mass^-1: %.3f", invmass);
                nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                nv_float inertia = nvRigidBody_get_inertia(selection);
                sprintf(fmt_buf, "Inertia: %.3f", inertia);
                nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                nv_float invinertia = selection->invinertia;
                sprintf(fmt_buf, "Inertia^-1: %.3f", invinertia);
                nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                nk_layout_row_dynamic(example.ui_ctx, 1, 1);
                nk_spacing(example.ui_ctx, 1);
                nk_layout_row_dynamic(example.ui_ctx, 16, 1);

                size_t n_shapes = selection->shapes->size;
                sprintf(fmt_buf, "Shapes: %llu", (unsigned long long)n_shapes);
                nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                nvPersistentContactPair *contacts = NULL;

                void *map_val;
                size_t l = 0;
                while (nvHashMap_iter(example.space->contacts, &l, &map_val)) {
                    nvPersistentContactPair *pcp = map_val;

                    if (pcp->body_a->id == selection->id || pcp->body_b->id == selection->id) {
                        contacts = pcp;
                        break;
                    }
                }

                if (contacts) {
                    if (contacts->contact_count >= 1) {
                        if (nk_tree_push(example.ui_ctx, NK_TREE_TAB, "Contact #1", NK_MINIMIZED)) {
                            nk_layout_row_dynamic(example.ui_ctx, 16, 1);

                            sprintf(fmt_buf, "ID: %llu", (unsigned long long)(contacts->contacts[0].id));
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            sprintf(fmt_buf, "Shape A: %u", contacts->shape_a->id);
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            sprintf(fmt_buf, "Shape B: %u", contacts->shape_b->id);
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            sprintf(fmt_buf, "Body A: %u", contacts->body_a->id);
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            sprintf(fmt_buf, "Body B: %u", contacts->body_b->id);
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            sprintf(fmt_buf, "Depth: %.2f", contacts->contacts[0].separation);
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            sprintf(fmt_buf, "Normal λ: %.2f", contacts->contacts[0].solver_info.normal_impulse);
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            sprintf(fmt_buf, "Tangent λ: %.2f", contacts->contacts[0].solver_info.tangent_impulse);
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            nk_tree_pop(example.ui_ctx);
                        }
                    }
                    if (contacts->contact_count == 2) {
                        if (nk_tree_push(example.ui_ctx, NK_TREE_TAB, "Contact #2", NK_MINIMIZED)) {
                            nk_layout_row_dynamic(example.ui_ctx, 16, 1);

                            sprintf(fmt_buf, "ID: %llu", (unsigned long long)(contacts->contacts[1].id));
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            sprintf(fmt_buf, "Shape A: %u", contacts->shape_a->id);
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            sprintf(fmt_buf, "Shape B: %u", contacts->shape_b->id);
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            sprintf(fmt_buf, "Body A: %u", contacts->body_a->id);
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            sprintf(fmt_buf, "Body B: %u", contacts->body_b->id);
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            sprintf(fmt_buf, "Depth: %.2f", contacts->contacts[1].separation);
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            sprintf(fmt_buf, "Normal λ: %.2f", contacts->contacts[1].solver_info.normal_impulse);
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            sprintf(fmt_buf, "Tangent λ: %.2f", contacts->contacts[1].solver_info.tangent_impulse);
                            nk_label(example.ui_ctx, fmt_buf, NK_TEXT_LEFT);

                            nk_tree_pop(example.ui_ctx);
                        }
                    }
                }
            }
            nk_end(example.ui_ctx);
        }
        }

        // Clear before updating example entry
        nv_clear(30.0f/255.0f, 27.0f/255.0f, 36.0f/255.0f, 1.0f);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glEnable(GL_BLEND);
        tri_vertices_index = 0;
        tri_colors_index = 0;
        vao0_count = 0;
        line_vertices_index = 0;
        line_colors_index = 0;
        vao1_count = 0;

        if (draw_ui) {
        if (
            nk_begin(
                example.ui_ctx,
                example_entries[current_example].name,
                nk_rect((float)example.window_width - 250.0f, example.window_height - 300.0f, 250.0f, 300.0f),
                NK_WINDOW_TITLE | NK_WINDOW_MOVABLE | NK_WINDOW_MINIMIZABLE
            )
        ) {
            example_entries[current_example].update(&example);

            // The spacial query timings get reset before the UI is drawn again.
            raycast_profiler = example.space->profiler.casts + example.space->profiler.queries;
        }
        nk_end(example.ui_ctx);

        }

        nvProfiler profiler_sample = {0};
        double profiler_casts = example.space->profiler.casts;
        double profiler_queries = example.space->profiler.queries;
        nv_bool profiler_sample_ready = !space_paused || space_one_step;
        if (profiler_sample_ready) {
            nvSpace_step(example.space);
            example.step++;
            space_one_step = false;

            if (example.step == 500) {
                last_state_hash = nvSpace_get_state_hash(example.space);
                printf(
                    "State hash at 500th frame for scene \"%s\": 0x%016llX%016llX\n",
                    example_entries[current_example].name,
                    last_state_hash.high, last_state_hash.low
                );
            }

            profiler_sample = example.space->profiler;
            profiler_sample.casts += profiler_casts;
            profiler_sample.queries += profiler_queries;

            #ifdef NV_MPM_EXTENSION
                nvMPMSpace_step(example.mpm, example.space, nvSpace_get_settings(example.space)->dt, 5);

                int dx, dy;
                nv_uint32 btns = SDL_GetRelativeMouseState(&dx, &dy);
                nvVector2 rel = NV_VECTOR2((nv_float)dx, (nv_float)dy);
                if (btns & SDL_BUTTON(SDL_BUTTON_RIGHT))
                    nvMPMSpace_apply_brush(
                        example.mpm,
                        example.before_zoom,
                        mpm_brush_radius,
                        rel,
                        nvMPMBrushType_DRAG
                    );
            #endif
        }
        else {
            NV_TRACY_FRAMEMARK;
            example.space->profiler.casts = 0.0;
            example.space->profiler.queries = 0.0;
        }

        if (draw_profiler_graph) {
            nv_profiler_window(
                draw_ui ? example.ui_ctx : NULL,
                &prof_graph,
                profiler_sample_ready ? &profiler_sample : NULL,
                nk_rect(20, 20, 900, 420)
            );
        }

        nvPrecisionTimer_start(&render_timer);

        if (raycast) {
            nvVector2 p0 = NV_VECTOR2(64.0, 36.0);

            nvArray *results = nvSpace_cast_ray(
                example.space,
                p0,
                example.before_zoom,
                nvCollisionFilter_default,
                nvRayCastOrder_CLOSEST_FIRST
            );

            nvVector2 p1 = example.before_zoom;
            p0 = world_to_screen(&example, p0);
            p0 = normalize_coords(&example, p0);
            p1 = world_to_screen(&example, p1);
            p1 = normalize_coords(&example, p1);

            ADD_LINE(p0.x, p0.y, 0.0, 0.0, 0.0, 0.0);
            ADD_LINE(p0.x, p0.y, 0.0, 1.0, 0.0, 1.0);
            ADD_LINE(p1.x, p1.y, 0.0, 1.0, 0.0, 1.0);
            ADD_LINE(p1.x, p1.y, 0.0, 0.0, 0.0, 0.0);

            for (size_t i = 0; i < results->size; i++) {
                nvRayCastResult result = NV_ARRAY_AT(results, i, nvRayCastResult);

                nvVector2 p0 = result.position;
                nvVector2 p1 = nvVector2_add(p0, result.normal);
                p0 = world_to_screen(&example, p0);
                p0 = normalize_coords(&example, p0);
                p1 = world_to_screen(&example, p1);
                p1 = normalize_coords(&example, p1);

                ADD_LINE(p0.x, p0.y, 0.0, 0.0, 0.0, 0.0);
                ADD_LINE(p0.x, p0.y, 1.0, 0.0, 0.0, 1.0);
                ADD_LINE(p1.x, p1.y, 1.0, 0.0, 0.0, 1.0);
                ADD_LINE(p1.x, p1.y, 0.0, 0.0, 0.0, 0.0);
            }

            nvArray_free(results);
        }

        if (draw_shapes) {
            nvSpace_visit_geometry(example.space, &example);
        }

        if (draw_aabbs) {
            nvRigidBody *body;
            size_t body_iter = 0;
            while (nvSpace_iter_bodies(example.space, &body, &body_iter)) {
                nvShape *shape;
                size_t shape_iter = 0;
                while (nvRigidBody_iter_shapes(body, &shape, &shape_iter)) {
                    nvAABB saabb = nvShape_get_aabb(shape, nvRigidBody_get_local_transform(body));
                    nvVector2 p0 = NV_VECTOR2(saabb.min_x, saabb.min_y);
                    nvVector2 p1 = NV_VECTOR2(saabb.max_x, saabb.min_y);
                    nvVector2 p2 = NV_VECTOR2(saabb.max_x, saabb.max_y);
                    nvVector2 p3 = NV_VECTOR2(saabb.min_x, saabb.max_y);
                    p0 = world_to_screen(&example, p0);
                    p0 = normalize_coords(&example, p0);
                    p1 = world_to_screen(&example, p1);
                    p1 = normalize_coords(&example, p1);
                    p2 = world_to_screen(&example, p2);
                    p2 = normalize_coords(&example, p2);
                    p3 = world_to_screen(&example, p3);
                    p3 = normalize_coords(&example, p3);

                    ADD_LINE(p0.x, p0.y, 0.0, 0.0, 0.0, 0.0);
                    ADD_LINE(p0.x, p0.y, 0.0, 1.0, 0.0, 0.4);
                    ADD_LINE(p1.x, p1.y, 0.0, 1.0, 0.0, 0.4);
                    ADD_LINE(p2.x, p2.y, 0.0, 1.0, 0.0, 0.4);
                    ADD_LINE(p3.x, p3.y, 0.0, 1.0, 0.0, 0.4);
                    ADD_LINE(p0.x, p0.y, 0.0, 1.0, 0.0, 0.4);
                    ADD_LINE(p0.x, p0.y, 0.0, 0.0, 0.0, 0.0);
                }

                nvAABB aabb = nvRigidBody_get_aabb(body);
                nvVector2 p0 = NV_VECTOR2(aabb.min_x, aabb.min_y);
                nvVector2 p1 = NV_VECTOR2(aabb.max_x, aabb.min_y);
                nvVector2 p2 = NV_VECTOR2(aabb.max_x, aabb.max_y);
                nvVector2 p3 = NV_VECTOR2(aabb.min_x, aabb.max_y);
                p0 = world_to_screen(&example, p0);
                p0 = normalize_coords(&example, p0);
                p1 = world_to_screen(&example, p1);
                p1 = normalize_coords(&example, p1);
                p2 = world_to_screen(&example, p2);
                p2 = normalize_coords(&example, p2);
                p3 = world_to_screen(&example, p3);
                p3 = normalize_coords(&example, p3);

                ADD_LINE(p0.x, p0.y, 0.0, 0.0, 0.0, 0.0);
                ADD_LINE(p0.x, p0.y, 0.0, 1.0, 0.0, 1.0);
                ADD_LINE(p1.x, p1.y, 0.0, 1.0, 0.0, 1.0);
                ADD_LINE(p2.x, p2.y, 0.0, 1.0, 0.0, 1.0);
                ADD_LINE(p3.x, p3.y, 0.0, 1.0, 0.0, 1.0);
                ADD_LINE(p0.x, p0.y, 0.0, 1.0, 0.0, 1.0);
                ADD_LINE(p0.x, p0.y, 0.0, 0.0, 0.0, 0.0);
            }
        }

        if (selection) {
            nvAABB aabb = nvRigidBody_get_aabb(selection);
            nvVector2 p0 = NV_VECTOR2(aabb.min_x, aabb.min_y);
            nvVector2 p1 = NV_VECTOR2(aabb.max_x, aabb.min_y);
            nvVector2 p2 = NV_VECTOR2(aabb.max_x, aabb.max_y);
            nvVector2 p3 = NV_VECTOR2(aabb.min_x, aabb.max_y);
            p0 = world_to_screen(&example, p0);
            p0 = normalize_coords(&example, p0);
            p1 = world_to_screen(&example, p1);
            p1 = normalize_coords(&example, p1);
            p2 = world_to_screen(&example, p2);
            p2 = normalize_coords(&example, p2);
            p3 = world_to_screen(&example, p3);
            p3 = normalize_coords(&example, p3);

            ADD_LINE(p0.x, p0.y, 0.0, 0.0, 0.0, 0.0);
            ADD_LINE(p0.x, p0.y, 1.0, 0.19, 1.0, 1.0);
            ADD_LINE(p1.x, p1.y, 1.0, 0.19, 1.0, 1.0);
            ADD_LINE(p2.x, p2.y, 1.0, 0.19, 1.0, 1.0);
            ADD_LINE(p3.x, p3.y, 1.0, 0.19, 1.0, 1.0);
            ADD_LINE(p0.x, p0.y, 1.0, 0.19, 1.0, 1.0);
            ADD_LINE(p0.x, p0.y, 0.0, 0.0, 0.0, 0.0);

            nvPersistentContactPair *contacts = NULL;
            void *map_val;
            size_t l = 0;
            while (nvHashMap_iter(example.space->contacts, &l, &map_val)) {
                nvPersistentContactPair *pcp = map_val;

                if (pcp->body_a->id == selection->id || pcp->body_b->id == selection->id) {
                    contacts = pcp;

                    {
                        nvRigidBody *other = contacts->body_a;
                        if (contacts->body_a->id == selection->id)
                            other = contacts->body_b;

                        nvAABB aabb = nvRigidBody_get_aabb(other);
                        nvVector2 p0 = NV_VECTOR2(aabb.min_x, aabb.min_y);
                        nvVector2 p1 = NV_VECTOR2(aabb.max_x, aabb.min_y);
                        nvVector2 p2 = NV_VECTOR2(aabb.max_x, aabb.max_y);
                        nvVector2 p3 = NV_VECTOR2(aabb.min_x, aabb.max_y);
                        p0 = world_to_screen(&example, p0);
                        p0 = normalize_coords(&example, p0);
                        p1 = world_to_screen(&example, p1);
                        p1 = normalize_coords(&example, p1);
                        p2 = world_to_screen(&example, p2);
                        p2 = normalize_coords(&example, p2);
                        p3 = world_to_screen(&example, p3);
                        p3 = normalize_coords(&example, p3);

                        ADD_LINE(p0.x, p0.y, 0.0, 0.0, 0.0, 0.0);
                        ADD_LINE(p0.x, p0.y, 1.0, 0.39, 0.15, 1.0);
                        ADD_LINE(p1.x, p1.y, 1.0, 0.39, 0.15, 1.0);
                        ADD_LINE(p2.x, p2.y, 1.0, 0.39, 0.15, 1.0);
                        ADD_LINE(p3.x, p3.y, 1.0, 0.39, 0.15, 1.0);
                        ADD_LINE(p0.x, p0.y, 1.0, 0.39, 0.15, 1.0);
                        ADD_LINE(p0.x, p0.y, 0.0, 0.0, 0.0, 0.0);
                    }
                }
            }
        }

        if (draw_positions) {
            nvRigidBody *body;
            size_t body_iter = 0;
            while (nvSpace_iter_bodies(example.space, &body, &body_iter)) {
                {
                    nvVector2 origin = nvRigidBody_get_local_transform(body).position;
                    nvVector2 arm0 = nvVector2_rotate(NV_VECTOR2(0.3f, 0.0f), nvRigidBody_get_angle(body));
                    nvVector2 arm1 = nvVector2_perpr(arm0);
                    arm0 = nvVector2_add(arm0, origin);
                    arm1 = nvVector2_add(arm1, origin);

                    origin = world_to_screen(&example, origin);
                    origin = normalize_coords(&example, origin);
                    arm0 = world_to_screen(&example, arm0);
                    arm0 = normalize_coords(&example, arm0);
                    arm1 = world_to_screen(&example, arm1);
                    arm1 = normalize_coords(&example, arm1);

                    ADD_LINE(arm0.x, arm0.y, 0.0, 0.0, 0.0, 0.0);
                    ADD_LINE(arm0.x, arm0.y, 1.0, 0.0, 1.0, 1.0);
                    ADD_LINE(origin.x, origin.y, 1.0, 0.0, 1.0, 1.0);
                    ADD_LINE(origin.x, origin.y, 0.0, 1.0, 1.0, 1.0);
                    ADD_LINE(arm1.x, arm1.y, 0.0, 1.0, 1.0, 1.0);
                    ADD_LINE(arm1.x, arm1.y, 0.0, 1.0, 1.0, 0.0);
                }
                {
                    nvVector2 com = nvRigidBody_get_position(body);
                    nvVector2 arm0 = nvVector2_rotate(NV_VECTOR2(0.5, 0.0), nvRigidBody_get_angle(body));
                    nvVector2 arm1 = nvVector2_perpr(arm0);
                    arm0 = nvVector2_add(arm0, com);
                    arm1 = nvVector2_add(arm1, com);

                    com = world_to_screen(&example, com);
                    com = normalize_coords(&example, com);
                    arm0 = world_to_screen(&example, arm0);
                    arm0 = normalize_coords(&example, arm0);
                    arm1 = world_to_screen(&example, arm1);
                    arm1 = normalize_coords(&example, arm1);

                    ADD_LINE(arm0.x, arm0.y, 0.0, 0.0, 0.0, 0.0);
                    ADD_LINE(arm0.x, arm0.y, 1.0, 0.0, 0.0, 1.0);
                    ADD_LINE(com.x, com.y, 1.0, 0.0, 0.0, 1.0);
                    ADD_LINE(com.x, com.y, 0.0, 1.0, 0.0, 1.0);
                    ADD_LINE(arm1.x, arm1.y, 0.0, 1.0, 0.0, 1.0);
                    ADD_LINE(arm1.x, arm1.y, 0.0, 1.0, 0.0, 0.0);
                }
            }
        }

        if (draw_velocities) {
            nvRigidBody *body;
            size_t body_iter = 0;
            while (nvSpace_iter_bodies(example.space, &body, &body_iter)) {
                if (body->type == nvRigidBodyType_STATIC) continue;

                nvVector2 com = nvRigidBody_get_position(body);
                nvVector2 v = nvVector2_mul(nvRigidBody_get_linear_velocity(body), 1.0f);
                v = nvVector2_add(v, com);

                com = world_to_screen(&example, com);
                com = normalize_coords(&example, com);
                v = world_to_screen(&example, v);
                v = normalize_coords(&example, v);

                ADD_LINE(v.x, v.y, 0.0, 0.0, 0.0, 0.0);
                ADD_LINE(v.x, v.y, 0.82, 1.0, 0.19, 1.0);
                ADD_LINE(com.x, com.y, 0.82, 1.0, 0.19, 1.0);
                ADD_LINE(com.x, com.y, 0.0, 0.0, 0.0, 0.0);
            }
        }

        if (draw_constraints) {
            nvConstraint *cons;
            size_t cons_iter = 0;
            while (nvSpace_iter_constraints(example.space, &cons, &cons_iter)) {
                switch (cons->type) {
                    case nvConstraintType_DISTANCE: {
                        nvVector2 a = nvDistanceConstraint_get_anchor_a(cons);
                        nvVector2 b = nvDistanceConstraint_get_anchor_b(cons);

                        if (cons->a) a = nvVector2_add(nvVector2_rotate(a, nvRigidBody_get_angle(cons->a)), nvRigidBody_get_position(cons->a));
                        if (cons->b) b = nvVector2_add(nvVector2_rotate(b, nvRigidBody_get_angle(cons->b)), nvRigidBody_get_position(cons->b));
                        nvVector2 a0 = a;
                        nvVector2 b0 = b;

                        a = world_to_screen(&example, a);
                        b = world_to_screen(&example, b);
                        a = normalize_coords(&example, a);
                        b = normalize_coords(&example, b);

                        ADD_LINE(a.x, a.y, 0.0, 0.0, 0.0, 0.0);
                        ADD_LINE(
                            a.x, a.y,
                            example.theme.distance_constraint.r,
                            example.theme.distance_constraint.g,
                            example.theme.distance_constraint.b,
                            1.0
                        );
                        ADD_LINE(
                            b.x, b.y,
                            example.theme.distance_constraint.r,
                            example.theme.distance_constraint.g,
                            example.theme.distance_constraint.b,
                            1.0
                        );
                        ADD_LINE(b.x, b.y, 0.0, 0.0, 0.0, 0.0);

                        if (nvDistanceConstraint_get_limits(cons)) {
                            nvVector2 dir = nvVector2_normalize(nvVector2_sub(b0, a0));
                            nvVector2 t = nvVector2_perp(dir);
                            nvVector2 lower = nvVector2_add(a0, nvVector2_mul(dir, nvDistanceConstraint_get_lower_length(cons)));
                            nvVector2 upper = nvVector2_add(a0, nvVector2_mul(dir, nvDistanceConstraint_get_upper_length(cons)));

                            nv_float bar = 0.5f;
                            nvVector2 lower0 = nvVector2_add(lower, nvVector2_mul(t, -bar));
                            nvVector2 lower1 = nvVector2_add(lower, nvVector2_mul(t, bar));
                            nvVector2 upper0 = nvVector2_add(upper, nvVector2_mul(t, -bar));
                            nvVector2 upper1 = nvVector2_add(upper, nvVector2_mul(t, bar));

                            lower0 = world_to_screen(&example, lower0);
                            lower1 = world_to_screen(&example, lower1);
                            lower0 = normalize_coords(&example, lower0);
                            lower1 = normalize_coords(&example, lower1);
                            upper0 = world_to_screen(&example, upper0);
                            upper1 = world_to_screen(&example, upper1);
                            upper0 = normalize_coords(&example, upper0);
                            upper1 = normalize_coords(&example, upper1);

                            ADD_LINE(lower0.x, lower0.y, 0.0, 0.0, 0.0, 0.0);
                            ADD_LINE(
                                lower0.x, lower0.y,
                                0.655,
                                0.941,
                                0.384,
                                1.0
                            );
                            ADD_LINE(
                                lower1.x, lower1.y,
                                0.655,
                                0.941,
                                0.384,
                                1.0
                            );
                            ADD_LINE(lower1.x, lower1.y, 0.0, 0.0, 0.0, 0.0);

                            ADD_LINE(upper0.x, upper0.y, 0.0, 0.0, 0.0, 0.0);
                            ADD_LINE(
                                upper0.x, upper0.y,
                                0.941,
                                0.459,
                                0.384,
                                1.0
                            );
                            ADD_LINE(
                                upper1.x, upper1.y,
                                0.941,
                                0.459,
                                0.384,
                                1.0
                            );
                            ADD_LINE(upper1.x, upper1.y, 0.0, 0.0, 0.0, 0.0);
                        }

                        break;
                    }
                    case nvConstraintType_HINGE: {
                        nvHingeConstraint *hinge_cons = cons->def;

                        nvVector2 pa, pb;
                        nvVector2 p;

                        if (cons->a) {
                            p = nvRigidBody_get_position(cons->a);
                            pa = nvVector2_add(p, hinge_cons->xanchor_a);
                        }
                        else {
                            p = hinge_cons->anchor;
                            pa = hinge_cons->anchor;
                        }
                        p = world_to_screen(&example, p);
                        p = normalize_coords(&example, p);
                        pa = world_to_screen(&example, pa);
                        pa = normalize_coords(&example, pa);

                        ADD_LINE(p.x, p.y, 0.0, 0.0, 0.0, 0.0);
                        ADD_LINE(
                            p.x, p.y,
                            example.theme.hinge_constraint.r,
                            example.theme.hinge_constraint.g,
                            example.theme.hinge_constraint.b,
                            1.0
                        );
                        ADD_LINE(
                            pa.x, pa.y,
                            example.theme.hinge_constraint.r,
                            example.theme.hinge_constraint.g,
                            example.theme.hinge_constraint.b,
                            1.0
                        );
                        ADD_LINE(pa.x, pa.y, 0.0, 0.0, 0.0, 0.0);

                        if (cons->b) {
                            p = nvRigidBody_get_position(cons->b);
                            pb = nvVector2_add(p, hinge_cons->xanchor_b);
                        }
                        else {
                            p = hinge_cons->anchor;
                            pb = hinge_cons->anchor;
                        }
                        p = world_to_screen(&example, p);
                        p = normalize_coords(&example, p);
                        pb = world_to_screen(&example, pb);
                        pb = normalize_coords(&example, pb);

                        ADD_LINE(p.x, p.y, 0.0, 0.0, 0.0, 0.0);
                        ADD_LINE(
                            p.x, p.y,
                            example.theme.hinge_constraint.r,
                            example.theme.hinge_constraint.g,
                            example.theme.hinge_constraint.b,
                            1.0
                        );
                        ADD_LINE(
                            pb.x, pb.y,
                            example.theme.hinge_constraint.r,
                            example.theme.hinge_constraint.g,
                            example.theme.hinge_constraint.b,
                            1.0
                        );
                        ADD_LINE(pb.x, pb.y, 0.0, 0.0, 0.0, 0.0);

                        nvVector2 r = nvVector2_mul(nvVector2_add(pa, pb), 0.5);
                        float ar = (float)example.window_height / (float)example.window_width;
                        
                        nvVector2 radius = NV_VECTOR2(0.025f, 0.0f);
                        ADD_LINE(
                            r.x + radius.x * ar,
                            r.y + radius.y,
                            0.0,
                            0.0,
                            0.0,
                            0.0
                        );
                        for (size_t i = 0; i < 13; i++) {
                            radius = nvVector2_rotate(radius, 2.0 * NV_PI / 12.0);
                            ADD_LINE(
                                r.x + radius.x * ar,
                                r.y + radius.y,
                                example.theme.hinge_constraint.r * 2.0,
                                example.theme.hinge_constraint.g * 2.0,
                                example.theme.hinge_constraint.b * 2.0,
                                1.0
                            );
                        }
                        ADD_LINE(
                            r.x + radius.x * ar,
                            r.y + radius.y,
                            0.0,
                            0.0,
                            0.0,
                            0.0
                        );

                        if (hinge_cons->enable_limits) {
                            // If one of the anchors are static (NULL), do not
                            // rotate the drawn limits.
                            // If both bodies are valid, draw the limits in reference
                            // to body A.
                            nv_float angle = 0.0;
                            if (cons->a && cons->b) {
                                nv_float angle_b = nvRigidBody_get_angle(cons->b);
                                nv_float angle_a = nvRigidBody_get_angle(cons->a);
                                
                                // nv_float delta = nv_atan2(
                                //     nv_sin(angle_b - angle_a),
                                //     nv_cos(angle_b - angle_a)
                                // );

                                // angle = angle_a + delta * 0.5f;
                                // angle *= -1.0f;

                                angle = -angle_a;
                            }

                            // Reverse the reference point for limits if B is static
                            nv_float rot = -1.0f;
                            if (!cons->b) {
                                rot = 1.0f;
                            }

                            nvVector2 upper = nvVector2_rotate(
                                NV_VECTOR2(0.025f * 1.5f, 0.0f),
                                hinge_cons->upper_limit * rot + angle
                            );
                            nvVector2 lower = nvVector2_rotate(
                                NV_VECTOR2(0.025f * 1.5f, 0.0f),
                                hinge_cons->lower_limit * rot + angle
                            );
                            upper.x *= ar;
                            lower.x *= ar;
                            upper = nvVector2_add(r, upper);
                            lower = nvVector2_add(r, lower);

                            ADD_LINE(upper.x, upper.y, 0.0, 0.0, 0.0, 0.0);
                            ADD_LINE(upper.x, upper.y, 1.0, 0.376, 0.25, 1.0);
                            ADD_LINE(r.x, r.y, 1.0, 0.376, 0.25, 1.0);
                            ADD_LINE(r.x, r.y, 0.325, 0.615, 0.988, 1.0);
                            ADD_LINE(lower.x, lower.y, 0.325, 0.615, 0.988, 1.0);
                            ADD_LINE(lower.x, lower.y, 0.0, 0.0, 0.0, 0.0);
                            
                        }

                        break;
                    }
                    case nvConstraintType_SPLINE: {
                        nvSplineConstraint *spline_cons = cons->def;

                        nvVector2 va = spline_cons->controls[0];
                        nvVector2 vb = spline_cons->controls[1];

                        va = world_to_screen(&example, va);
                        va = normalize_coords(&example, va);
                        vb = world_to_screen(&example, vb);
                        vb = normalize_coords(&example, vb);

                        ADD_LINE(va.x, va.y, 0.0, 0.0, 0.0, 0.0);

                        for (int i = 0; i < spline_cons->num_controls; i++) {
                            va = spline_cons->controls[i];

                            nv_float s = 3.0 / example.zoom;
                            nvVector2 p0 = nvVector2_add(va, NV_VECTOR2(-s, -s));
                            nvVector2 p1 = nvVector2_add(va, NV_VECTOR2(-s, s));
                            nvVector2 p2 = nvVector2_add(va, NV_VECTOR2(s, s));
                            nvVector2 p3 = nvVector2_add(va, NV_VECTOR2(s, -s));

                            va = world_to_screen(&example, va);
                            va = normalize_coords(&example, va);
                            p0 = world_to_screen(&example, p0);
                            p0 = normalize_coords(&example, p0);
                            p1 = world_to_screen(&example, p1);
                            p1 = normalize_coords(&example, p1);
                            p2 = world_to_screen(&example, p2);
                            p2 = normalize_coords(&example, p2);
                            p3 = world_to_screen(&example, p3);
                            p3 = normalize_coords(&example, p3);

                            ADD_LINE(
                                va.x, va.y,
                                example.theme.spline_constraint.r,
                                example.theme.spline_constraint.g,
                                example.theme.spline_constraint.b,
                                0.19
                            );

                            ADD_TRIANGLE(
                                p0.x, p0.y,
                                p1.x, p1.y,
                                p2.x, p2.y,
                                example.theme.spline_constraint.r,
                                example.theme.spline_constraint.g,
                                example.theme.spline_constraint.b,
                                1.0
                            );

                            ADD_TRIANGLE(
                                p0.x, p0.y,
                                p2.x, p2.y,
                                p3.x, p3.y,
                                example.theme.spline_constraint.r,
                                example.theme.spline_constraint.g,
                                example.theme.spline_constraint.b,
                                1.0
                            );
                        }

                        ADD_LINE(va.x, va.y, 0.0, 0.0, 0.0, 0.0);

                        #define SPLINE_SAMPLES 200
                        nvVector2 sampled[SPLINE_SAMPLES];
                        sample_spline(spline_cons, sampled, SPLINE_SAMPLES);

                        va = sampled[0];
                        va = world_to_screen(&example, va);
                        va = normalize_coords(&example, va);
                        ADD_LINE(va.x, va.y, 0.0, 0.0, 0.0, 0.0);

                        for (size_t i = 0; i < SPLINE_SAMPLES; i++) {
                            va = sampled[i];

                            va = world_to_screen(&example, va);
                            va = normalize_coords(&example, va);

                            ADD_LINE(va.x, va.y, 1.0, 1.0, 1.0, 1.0);
                        }

                        ADD_LINE(va.x, va.y, 0.0, 0.0, 0.0, 0.0);

                        break;
                    }
                }
            }
        }

        if (draw_contacts) {
            void *map_val;
            size_t l = 0;
            while (nvHashMap_iter(example.space->contacts, &l, &map_val)) {
                nvPersistentContactPair *pcp = map_val;
                for (size_t c = 0; c < pcp->contact_count; c++) {
                    nvContact contact = pcp->contacts[c];

                    FColor color;
                    if (contact.is_persisted) {
                        color = (FColor){1.0, 0.2, 0.0, 1.0};
                    }
                    else {
                        color = (FColor){0.05, 1.0, 0.32, 1.0};
                    }

                    if (contact.separation > 0) {
                        color.a = 0.1;
                    }

                    nvVector2 pa = pcp->body_b->position;
                    nvVector2 p = nvVector2_add(pa, contact.anchor_b);

                    nv_float w = 3.2 / example.zoom;
                    nv_float h = w * 2.5;
                    nv_float a = nv_atan2(pcp->normal.y, pcp->normal.x);
                    nvVector2 r0 = nvVector2_rotate(NV_VECTOR2(0.0, w), a);
                    nvVector2 r1 = nvVector2_rotate(NV_VECTOR2(h, 0.0), a);
                    nvVector2 r2 = nvVector2_rotate(NV_VECTOR2(0.0, -w), a);
                    nvVector2 r3 = nvVector2_rotate(NV_VECTOR2(-h, 0.0), a);
                    nvVector2 p0 = nvVector2_add(p, r0);
                    nvVector2 p1 = nvVector2_add(p, r1);
                    nvVector2 p2 = nvVector2_add(p, r2);
                    nvVector2 p3 = nvVector2_add(p, r3);

                    // Draw either penetration depth or normal impulse
                    nv_float normal_mag;
                    if (draw_normal_impulses)
                        normal_mag = contact.solver_info.normal_impulse;
                    else
                        normal_mag = -contact.separation;

                    nvVector2 pn = nvVector2_add(p, nvVector2_mul(pcp->normal, normal_mag));

                    p0 = world_to_screen(&example, p0);
                    p0 = normalize_coords(&example, p0);
                    p1 = world_to_screen(&example, p1);
                    p1 = normalize_coords(&example, p1);
                    p2 = world_to_screen(&example, p2);
                    p2 = normalize_coords(&example, p2);
                    p3 = world_to_screen(&example, p3);
                    p3 = normalize_coords(&example, p3);
                    pn = world_to_screen(&example, pn);
                    pn = normalize_coords(&example, pn);
                    p = world_to_screen(&example, p);
                    p = normalize_coords(&example, p);

                    ADD_LINE(p.x, p.y, 0.0, 0.0, 0.0, 0.0);
                    ADD_LINE(
                        p.x, p.y,
                        1.0,
                        0.7,
                        0.7,
                        color.a
                    );
                    ADD_LINE(
                        pn.x, pn.y,
                        1.0,
                        0.7,
                        0.7,
                        color.a
                    );
                    ADD_LINE(p.x, p.y, 0.0, 0.0, 0.0, 0.0);

                    // Draw friction impulses
                    if (draw_friction_impulses) {
                        nv_float tangent_mag = contact.solver_info.tangent_impulse;
                        nvVector2 pt = nvVector2_add(
                            nvVector2_add(pa, contact.anchor_b), nvVector2_mul(nvVector2_perpr(pcp->normal), tangent_mag));
                        pt = world_to_screen(&example, pt);
                        pt = normalize_coords(&example, pt);

                        ADD_LINE(p.x, p.y, 0.0, 0.0, 0.0, 0.0);
                        ADD_LINE(
                            p.x, p.y,
                            1.0,
                            0.8,
                            0.7,
                            color.a
                        );
                        ADD_LINE(
                            pt.x, pt.y,
                            1.0,
                            0.8,
                            0.7,
                            color.a
                        );
                        ADD_LINE(p.x, p.y, 0.0, 0.0, 0.0, 0.0);
                    }

                    ADD_TRIANGLE(
                        p0.x, p0.y,
                        p1.x, p1.y,
                        p2.x, p2.y,
                        color.r,
                        color.g,
                        color.b,
                        color.a
                    );

                    ADD_TRIANGLE(
                        p0.x, p0.y,
                        p2.x, p2.y,
                        p3.x, p3.y,
                        color.r,
                        color.g,
                        color.b,
                        color.a
                    );
                }
            }
        }

        if (draw_broadphase) {
            if (example.space->bvh_context.node_count > 0) {
                nv_uint64 *depths = NV_MALLOC(sizeof(nv_uint64) * example.space->bvh_context.node_count);

                bvh_calc_depth(depths, &example.space->bvh_context, example.space->bvh, 1);
                nv_uint64 max_depth = bvh_max_depth(depths, &example.space->bvh_context, example.space->bvh);
                double iNV_MAX_depth = 1.0 / (double)max_depth;

                nvRefArray *stack = nvRefArray_new();
                nvBVHNode *current = example.space->bvh;

                while (stack->size != 0 || current) {
                    while (current) {
                        nvRefArray_add(stack, current);

                        if (current->is_leaf)
                            current = NULL;
                        else
                            current = &example.space->bvh_context.nodes[current->left];
                    }
                    // Current node is NULL at this point
                    // continue from stack

                    current = nvRefArray_pop(stack, stack->size - 1);

                    nvAABB saabb = current->aabb;
                    nvVector2 p0 = NV_VECTOR2(saabb.min_x, saabb.min_y);
                    nvVector2 p1 = NV_VECTOR2(saabb.max_x, saabb.min_y);
                    nvVector2 p2 = NV_VECTOR2(saabb.max_x, saabb.max_y);
                    nvVector2 p3 = NV_VECTOR2(saabb.min_x, saabb.max_y);
                    p0 = world_to_screen(&example, p0);
                    p0 = normalize_coords(&example, p0);
                    p1 = world_to_screen(&example, p1);
                    p1 = normalize_coords(&example, p1);
                    p2 = world_to_screen(&example, p2);
                    p2 = normalize_coords(&example, p2);
                    p3 = world_to_screen(&example, p3);
                    p3 = normalize_coords(&example, p3);

                    double t = (double)(depths[current->start_i]) / (double)(max_depth + 1);

                    FColor color = FColor_lerp((FColor){0.0, 0.0, 1.0, 1.0}, (FColor){1.0, 0.0, 0.0, 1.0}, t);

                    double alpha = 1.0 / (double)max_depth;
                    alpha *= 0.7;
                    ADD_TRIANGLE(p0.x, p0.y, p1.x, p1.y, p2.x, p2.y, color.r, color.g, color.b, alpha);
                    ADD_TRIANGLE(p0.x, p0.y, p3.x, p3.y, p2.x, p2.y, color.r, color.g, color.b, alpha);

                    ADD_LINE(p0.x, p0.y, color.r, color.g, color.b, 0.0);
                    ADD_LINE(p0.x, p0.y, color.r, color.g, color.b, 0.7);
                    ADD_LINE(p1.x, p1.y, color.r, color.g, color.b, 0.7);
                    ADD_LINE(p2.x, p2.y, color.r, color.g, color.b, 0.7);
                    ADD_LINE(p3.x, p3.y, color.r, color.g, color.b, 0.7);
                    ADD_LINE(p0.x, p0.y, color.r, color.g, color.b, 0.7);
                    ADD_LINE(p0.x, p0.y, color.r, color.g, color.b, 0.0);

                    if (current->is_leaf)
                        current = NULL;
                    else
                        current = &example.space->bvh_context.nodes[current->right];
                }

                nvRefArray_free(stack);
                NV_FREE(depths);
            }
        }

        // Draw MPM
        #ifdef NV_MPM_EXTENSION
        {
            // TODO: nvMPMSpace property
            nv_float boundary = 3.0f * example.mpm->cell_size;

            /* Draw particles */
            if (draw_mpm_particles) {
                for (size_t i = 0; i < example.mpm->n_particles; i++) {
                    nvVector2 p = example.mpm->particles.position[i];

                    p = world_to_screen(&example, p);
                    nv_float particle_size = 3.0f;
                    nvVector2 p1 = nvVector2_add(p, NV_VECTOR2(particle_size, 0.0f));
                    nvVector2 p2 = nvVector2_add(p, NV_VECTOR2(particle_size, particle_size));
                    nvVector2 p3 = nvVector2_add(p, NV_VECTOR2(0.0f, particle_size));

                    p = normalize_coords(&example, p);
                    p1 = normalize_coords(&example, p1);
                    p2 = normalize_coords(&example, p2);
                    p3 = normalize_coords(&example, p3);

                    FColor color;
                    if (example.mpm->particles.material[i] == nvMPMMaterial_ELASTIC) {
                        //color = (FColor){.r=0.1f, .g=1.0f, .b=0.6f, .a=0.75f};

                        nv_float Fdet = nvMatrix2_determinant(example.mpm->particles.F[i]);

                        if (Fdet > 0) {
                            color = FColor_lerp(
                                (FColor){0.572, 0.890, 0.349, 1.0},
                                (FColor){0.290, 0.627, 0.658, 1.0},
                                Fdet * 0.5
                            );
                        }
                        else {
                            color = FColor_lerp(
                                (FColor){1.0, 0.0, 0.0, 1.0},
                                (FColor){0.0, 1.0, 0.0, 1.0},
                                nv_fabs(Fdet) * 0.5
                            );
                        }
                    }
                    else if (example.mpm->particles.material[i] == nvMPMMaterial_FLUID) {
                        nvVector2 position = example.mpm->particles.position[i];
                        nvVector2 velocity = example.mpm->particles.velocity[i];
                        nv_float speed = nvVector2_len(velocity);

                        nvVector2 grid_position = NV_VECTOR2(
                            (position.x - example.mpm->grid_origin.x) / example.mpm->cell_size,
                            (position.y - example.mpm->grid_origin.y) / example.mpm->cell_size
                        );
                        nv_uint32 cell_idx_x = (nv_uint32)grid_position.x;
                        nv_uint32 cell_idx_y = (nv_uint32)grid_position.y;
                        nv_uint32 cell_idx = cell_idx_y * example.mpm->grid_width + cell_idx_x;
                        nv_float cell_mass = example.mpm->cells.mass[cell_idx];

                        nvMatrix2 C = example.mpm->particles.C[i];

                        nv_float curl = C.m[1] - C.m[2];

                        nv_float divergence = C.m[0] + C.m[3];

                        nv_float frobenius_norm = nv_sqrt(
                            C.m[0] * C.m[0] +
                            C.m[1] * C.m[1] +
                            C.m[2] * C.m[2] +
                            C.m[3] * C.m[3]
                        );


                        nv_float shear = 0.5f * (C.m[1] + C.m[2]);

                        cell_mass *= 0.07f;
                        cell_mass = nv_pow(6.0f, cell_mass) - 1.0f;
                        cell_mass = nv_fclamp(cell_mass, 0.0f, 1.0f);
                        if (cell_mass > 0.0f) {
                            color = FColor_lerp(
                                (FColor){0.325, 0.278, 0.960, 1.0},
                                (FColor){1.0, 1.0, 1.0, 1.0},
                                1.0f - cell_mass
                            );
                        }
                        else {
                            color = FColor_lerp(
                                (FColor){0.0, 1.0, 0.0, 1.0},
                                (FColor){1.0, 0.0, 0.0, 1.0},
                                nv_fabs(shear) * 0.5f
                            );
                        }

                        //color.r += nv_fabs(curl) * 0.01;
                        color.g += nv_fabs(speed) * 0.01;
                    }

                    ADD_TRIANGLE(p.x, p.y, p1.x, p1.y, p2.x, p2.y, color.r, color.g, color.b, color.a);
                    ADD_TRIANGLE(p.x, p.y, p3.x, p3.y, p2.x, p2.y, color.r, color.g, color.b, color.a);
                }
            }

            /* Draw grid */
            if (draw_mpm_bound) {
                nvAABB domain0 = {
                    example.mpm->grid_origin.x,
                    example.mpm->grid_origin.y,
                    (nv_float)example.mpm->grid_width * example.mpm->cell_size,
                    (nv_float)example.mpm->grid_height * example.mpm->cell_size
                };
                draw_aabb(&example, domain0, (FColor){1.0f, 1.0f, 1.0f, 0.15f});

                nvAABB domain = {
                    example.mpm->grid_origin.x + boundary,
                    example.mpm->grid_origin.y + boundary,
                    (nv_float)example.mpm->grid_width * example.mpm->cell_size - boundary,
                    (nv_float)example.mpm->grid_height * example.mpm->cell_size - boundary
                };
                draw_aabb(&example, domain, (FColor){1.0f, 1.0f, 1.0f, 0.5f});

                /* Draw brush */
                nv_uint32 btns = SDL_GetMouseState(NULL, NULL);
                if (btns & SDL_BUTTON(SDL_BUTTON_RIGHT)) {
                    nvVector2 vertices[CIRCLE_VERTICES];
                    nvVector2 arm = NV_VECTOR2(mpm_brush_radius, 0.0f);
                    for (size_t i = 0; i < CIRCLE_VERTICES; i++) {
                        vertices[i] = nvVector2_add(example.before_zoom, arm);
                        arm = nvVector2_rotate(arm, NV_TAU / (nv_float)CIRCLE_VERTICES);
                    }

                    nvVector2 v0 = vertices[0];
                    nvVector2 v0t = world_to_screen(&example, v0);
                    v0t = normalize_coords(&example, v0t);

                    ADD_LINE(v0t.x, v0t.y, 0.0, 0.0, 0.0, 0.0);

                    for (size_t j = 0; j < CIRCLE_VERTICES; j++) {
                        nvVector2 va = vertices[j];
                        nvVector2 vat = world_to_screen(&example, va);
                        vat = normalize_coords(&example, vat);

                        ADD_LINE(vat.x, vat.y, 1.0, 1.0, 1.0, 0.6)
                    }

                    ADD_LINE(v0t.x, v0t.y, 1.0, 1.0, 1.0, 0.6);
                    ADD_LINE(v0t.x, v0t.y, 0.0, 0.0, 0.0, 0.0);
                }
            }

            if (draw_mpm_cells) {
                nv_float grid_lines_alpha = 0.1f;
                for (size_t y = 0; y < example.mpm->grid_height; y++) {
                    nv_float x0 = example.mpm->grid_origin.x + boundary;
                    nv_float x1 = example.mpm->grid_width * example.mpm->cell_size - boundary;
                    nv_float yy = example.mpm->grid_origin.y + boundary + y * example.mpm->cell_size;
                    if (yy >= example.mpm->grid_origin.y + boundary + example.mpm->grid_height * example.mpm->cell_size - boundary * 2.0f) break;

                    nvVector2 start = NV_VECTOR2(x0, yy);
                    nvVector2 end = NV_VECTOR2(x1, yy);
                    start = world_to_screen(&example, start);
                    start = normalize_coords(&example, start);
                    end = world_to_screen(&example, end);
                    end = normalize_coords(&example, end);

                    ADD_LINE(start.x, start.y, 1.0f, 0.95f, 0.9f, 0.0f);
                    ADD_LINE(start.x, start.y, 1.0f, 0.95f, 0.9f, grid_lines_alpha);
                    ADD_LINE(end.x, end.y, 1.0f, 0.95f, 0.9f, grid_lines_alpha);
                    ADD_LINE(end.x, end.y, 1.0f, 0.95f, 0.9f, 0.0f);
                }
                for (size_t x = 0; x < example.mpm->grid_width; x++) {
                    nv_float y0 = example.mpm->grid_origin.y + boundary;
                    nv_float y1 = example.mpm->grid_height * example.mpm->cell_size - boundary;
                    nv_float xx = example.mpm->grid_origin.x + boundary + x * example.mpm->cell_size;
                    if (xx >= example.mpm->grid_origin.x + boundary + example.mpm->grid_width * example.mpm->cell_size - boundary * 2.0f) break;

                    nvVector2 start = NV_VECTOR2(xx, y0);
                    nvVector2 end = NV_VECTOR2(xx, y1);
                    start = world_to_screen(&example, start);
                    start = normalize_coords(&example, start);
                    end = world_to_screen(&example, end);
                    end = normalize_coords(&example, end);

                    ADD_LINE(start.x, start.y, 1.0f, 0.95f, 0.9f, 0.0f);
                    ADD_LINE(start.x, start.y, 1.0f, 0.95f, 0.9f, grid_lines_alpha);
                    ADD_LINE(end.x, end.y, 1.0f, 0.95f, 0.9f, grid_lines_alpha);
                    ADD_LINE(end.x, end.y, 1.0f, 0.95f, 0.9f, 0.0f);
                }
            }
        }
        #endif
        
        glBindBuffer(GL_ARRAY_BUFFER, vbos[0]);
        glBufferSubData(GL_ARRAY_BUFFER, 0, (tri_vertices_index) * sizeof(float), tri_vertices);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glBindBuffer(GL_ARRAY_BUFFER, vbos[1]);
        glBufferSubData(GL_ARRAY_BUFFER, 0, (tri_colors_index) * sizeof(float), tri_colors);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glBindBuffer(GL_ARRAY_BUFFER, vbos[2]);
        glBufferSubData(GL_ARRAY_BUFFER, 0, (line_vertices_index) * sizeof(float), line_vertices);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glBindBuffer(GL_ARRAY_BUFFER, vbos[3]);
        glBufferSubData(GL_ARRAY_BUFFER, 0, (line_colors_index) * sizeof(float), line_colors);
        glBindBuffer(GL_ARRAY_BUFFER, 0);

        nvPrecisionTimer_stop(&render_timer);
        render_time += render_timer.elapsed,

        nvPrecisionTimer_start(&render_timer);

        glUseProgram(program);
        nv_vao_render(vaos[0], GL_TRIANGLES, vao0_count);
        nv_vao_render(vaos[1], GL_LINE_STRIP, vao1_count);
        glUseProgram(0);

        nk_sdl_render(
            NK_ANTI_ALIASING_ON,
            NUKLEAR_MAX_VERTEX_MEMORY,
            NUKLEAR_MAX_ELEMENT_MEMORY
        );

        SDL_GL_SwapWindow(example.window);
        nvPrecisionTimer_stop(&render_timer);
        render_time += render_timer.elapsed,

        frame++;
    }

    nvSpace_free(example.space);

    nk_sdl_shutdown();

    NV_FREE(tri_vertices);
    NV_FREE(tri_colors);
    NV_FREE(line_vertices);
    NV_FREE(line_colors);

    glDeleteVertexArrays(2, vaos);
    glDeleteBuffers(4, vbos);
    glDeleteProgram(program);

    SDL_GL_DeleteContext(example.gl_ctx);
    SDL_DestroyWindow(example.window);
    SDL_Quit();

    printf("Exited with SDL error: '%s'\n", SDL_GetError());
    nv_check_leaks();

    return EXIT_SUCCESS;
}