# Optional SAM 3 object masks

The six-view dataset path can add frame-specific masks before feature extraction. The default path uses only geometric masks. The worker runs locally and sends no frames to a remote model. Install PyTorch and matching torchvision for the intended device in a dedicated Python 3.12 environment, then install `transformers>=5,<6`, Pillow and NumPy there. Request access through [Meta's SAM 3 checkpoint page](https://huggingface.co/facebook/sam3). Supply a complete local Transformers directory with safetensors weights, tokenizer, processor and configuration. Checkpoint access and license acceptance are up to the user. The application does not download weights.

~~~powershell
.\bin\splatter360.exe -i ride.360 --dataset-dir test-segmentation --duration 5 --fps 2 --device cuda --view-size 768 --sam3 C:\models\sam3 --sam3-python C:\venvs\sam\Scripts\python.exe --sam3-prompt person --sam3-prompt bicycle --sam3-threshold 0.5 --sam3-padding 4
~~~

The same flags work with a fresh video-to-PLY run. Omit the prompts to use person and bicycle. Supplying prompts replaces both defaults. Every matching instance is excluded, including bystanders. The worker runs independent image inference on each face. It does not track an individual over time. Default padding expands detections by four pixels at the selected resolution. Adjust padding from 0 to 32 and confidence from 0.01 to 0.99. Object masks only remove additional pixels, so omit the optional fixed cone to retain more background. The nadir and seam masks remain configurable.

Read sam3.log and sam3-result.json in the dataset folder and inspect masks/cam*/ before a long run. Zero detections can leave the geometric masks unchanged. An empty face or inference error stops the run before mapping. Start a fresh work directory on retry. The helper is embedded at configure time and launched using the explicit Python executable with isolated mode. Staged rigs already contain masks and cannot be changed with this option. The worker timeout is 24 hours.

Run `python tests/sam3_masks.py` for the offline mask-composition fixture. It uses synthetic detections and tests dilation, unions and isolation of shared mask files. Real checkpoint inference requires the licensed weights. See the [Transformers SAM 3 API](https://huggingface.co/docs/transformers/model_doc/sam3).
