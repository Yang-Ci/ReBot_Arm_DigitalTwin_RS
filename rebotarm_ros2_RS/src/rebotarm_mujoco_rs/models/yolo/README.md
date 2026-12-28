# YOLOE-11s segmentation weights

`objects.onnx` is the unmodified [prompted model from Yang-Ci/reBot_RS_Sim](https://github.com/Yang-Ci/reBot_RS_Sim/blob/80271950ded184cfcbf5e5dddadd7bd6a17899f4/web_mujoco/public/yolo/objects.onnx).
It is bundled for offline CPU inference. Its SHA-256 is
`d171223b05174f4171ce9f734925987e5227fbdc86bbd30c6a7234884afbfe4e`.

The three visual prompts are fixed in class order **red cube, blue block, yellow
cylinder**. Input is normalized RGB `[1,3,640,640]`. Outputs are raw predictions
`[1,39,8400]` and mask prototypes `[1,32,160,160]`. A generic COCO model is
incompatible with this decoder and grasp geometry.

The [upstream export instructions](https://github.com/Yang-Ci/reBot_RS_Sim/blob/80271950ded184cfcbf5e5dddadd7bd6a17899f4/web_mujoco/public/yolo/README.md)
identify Ultralytics 8.4.35, PyTorch 2.6.0, ONNX 1.17.0 and the
[YOLOE-11s-seg checkpoint](https://github.com/ultralytics/assets/releases/download/v8.3.0/yoloe-11s-seg.pt)
(SHA-256 `8e439445c87338b79d9ce21dec109f4621e26df67e94d26ea1a98c1e64dce3e3`).
The [export script, reference image and boxes](https://github.com/Yang-Ci/reBot_RS_Sim/tree/80271950ded184cfcbf5e5dddadd7bd6a17899f4/web_mujoco/scripts)
are needed only to change the prompts.

Model license per upstream: Ultralytics [AGPL-3.0](LICENSE) or
[Enterprise](https://www.ultralytics.com/license). This notice applies to the
model separately from the ROS package's Apache-2.0 code.
