#pragma once

// Start camera, buffers and the detect task. Halts with a message on failure.
void cam_begin();

// Call from loop(): grab a frame, hand it to detection, stream the picture to view.py.
void cam_loop();
