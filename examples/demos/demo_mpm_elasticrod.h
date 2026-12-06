/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "../common.h"


int elasticrod_width = 50;
int elasticrod_height = 15;
int elasticrod_static_cols = 2;
nv_bool elasticrod_both_sides_static = true;
nv_float elasticrod_lambda = 3000.0f;
nv_float elasticrod_mu = 9000.0f;
nv_float elasticrod_aff = 1.0f;

void MPMElasticRod_setup(ExampleContext *example) {
    #ifdef NV_MPM_EXTENSION
        for (int y = 0; y < elasticrod_height; y++) {
            for (int x = 0; x < elasticrod_width; x++) {

                nv_bool is_static = false;
                if (x > elasticrod_width - 1 - elasticrod_static_cols) {
                    is_static = true;
                }
                if (elasticrod_both_sides_static && x < elasticrod_static_cols) {
                    is_static = true;
                }

                nvVector2 center = NV_VECTOR2(
                    example->mpm->grid_origin.x + (nv_float)example->mpm->grid_width * example->mpm->cell_size * 0.5f,
                    example->mpm->grid_origin.x + (nv_float)example->mpm->grid_height * example->mpm->cell_size * 0.5f
                );
                nv_float w_offset = (nv_float)elasticrod_width * (example->mpm->cell_size * 0.5f) * 0.5f;
                nv_float h_offset = (nv_float)elasticrod_height * (example->mpm->cell_size * 0.5f) * 0.5f;
                nvVector2 position = NV_VECTOR2(
                    center.x - w_offset + (nv_float)x * (example->mpm->cell_size * 0.5f),
                    center.y - h_offset + (nv_float)y * (example->mpm->cell_size * 0.5f)
                );

                nvMPMSpace_add_elastic_particle(
                    example->mpm,
                    position,
                    nvVector2_zero,
                    1.0f * example->mpm->cell_size * example->mpm->cell_size,
                    0.0f, // volume0
                    elasticrod_lambda,
                    elasticrod_mu,
                    elasticrod_aff, // affine conservation
                    is_static,
                    0
                );
            }
        }
        nvMPMSolver_calculate_volume(example->mpm);
    #endif
}

void MPMElasticRod_update(ExampleContext *example) {
    char display_buf[32];
    const float ratio[] = {0.25f, 0.62f, 0.13f};
    nv_bool changed = false;

    {
        nk_layout_row(example->ui_ctx, NK_DYNAMIC, 16, 3, ratio);

        nk_label(example->ui_ctx, "Width", NK_TEXT_LEFT);

        if (nk_slider_int(example->ui_ctx, 5, &elasticrod_width, 150, 1))
            changed = true;
        
        sprintf(display_buf, "%d", elasticrod_width);
        nk_label(example->ui_ctx, display_buf, NK_TEXT_LEFT);
    }
    {
        nk_layout_row(example->ui_ctx, NK_DYNAMIC, 16, 3, ratio);

        nk_label(example->ui_ctx, "Height", NK_TEXT_LEFT);

        if (nk_slider_int(example->ui_ctx, 1, &elasticrod_height, 100, 1))
            changed = true;
        
        sprintf(display_buf, "%d", elasticrod_height);
        nk_label(example->ui_ctx, display_buf, NK_TEXT_LEFT);
    }
    {
        nk_layout_row(example->ui_ctx, NK_DYNAMIC, 16, 3, ratio);

        nk_label(example->ui_ctx, "Pinned", NK_TEXT_LEFT);

        if (nk_slider_int(example->ui_ctx, 1, &elasticrod_static_cols, 10, 1))
            changed = true;
        
        sprintf(display_buf, "%d", elasticrod_static_cols);
        nk_label(example->ui_ctx, display_buf, NK_TEXT_LEFT);
    }
    {
        nk_layout_row(example->ui_ctx, NK_DYNAMIC, 16, 3, ratio);

        nk_label(example->ui_ctx, "Lamé λ", NK_TEXT_LEFT);
    
        if (nk_slider_float(example->ui_ctx, 1.0f, &elasticrod_lambda, 50000.0f, 1.0f))
            changed = true;
        
        sprintf(display_buf, "%.1f", elasticrod_lambda);
        nk_label(example->ui_ctx, display_buf, NK_TEXT_LEFT);
    }
    {
        nk_layout_row(example->ui_ctx, NK_DYNAMIC, 16, 3, ratio);

        nk_label(example->ui_ctx, "Lamé μ", NK_TEXT_LEFT);
    
        if (nk_slider_float(example->ui_ctx, 1.0f, &elasticrod_mu, 150000.0f, 1.0f))
            changed = true;
        
        sprintf(display_buf, "%.1f", elasticrod_mu);
        nk_label(example->ui_ctx, display_buf, NK_TEXT_LEFT);
    }
    {
        nk_layout_row(example->ui_ctx, NK_DYNAMIC, 16, 3, ratio);

        nk_label(example->ui_ctx, "C cnsrv.", NK_TEXT_LEFT);
    
        if (nk_slider_float(example->ui_ctx, 0.0f, &elasticrod_aff, 1.0f, 0.01f))
            changed = true;
        
        sprintf(display_buf, "%.3f", elasticrod_aff);
        nk_label(example->ui_ctx, display_buf, NK_TEXT_LEFT);
    }

    nk_layout_row_dynamic(example->ui_ctx, 16, 1);
    if (nk_checkbox_label(example->ui_ctx, "Pin both sides?", &elasticrod_both_sides_static))
        changed = true;

    if (changed) {
        ExampleContext_reset(example);
    }
}