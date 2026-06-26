from ultralytics import YOLO
import os

def main():
    workspace = os.path.join(os.path.expanduser('~'), 'ros2_ws', 'src', 'target_tracking_sim')
    dataset_yaml = os.path.join(workspace, 'yolo_dataset', 'dataset.yaml')
    
    print("\n==============================================")
    print("Loading Base Model (yolov8n.pt)...")
    print("==============================================\n")
    
    # Check if the dataset exists
    if not os.path.exists(dataset_yaml):
        print(f"Error: {dataset_yaml} not found.")
        print("Please run 'python3 dataset_generator.py' first to generate the images!")
        return

    model = YOLO('yolov8n.pt')
    
    print("\n==============================================")
    print(f"Starting Training on 500 Gazebo Images")
    print("Target: 15 Epochs")
    print("==============================================\n")
    
    # Train the model with progress tracking
    results = model.train(
        data=dataset_yaml,
        epochs=15,
        imgsz=640,
        batch=16,
        project=os.path.join(workspace, 'yolo_dataset'),
        name='target_tracker_model',
        exist_ok=True,
        # Heavy data augmentation to prevent overfitting on Gazebo's flat ground
        hsv_h=0.015,
        hsv_s=0.7,
        hsv_v=0.4,
        degrees=180.0,
        scale=0.5,
        fliplr=0.5,
        mosaic=1.0,
        verbose=True  # Will display tqdm progress bar for epochs
    )
    
    print("\n==============================================")
    print("Training Complete!")
    best_weights = os.path.join(workspace, 'yolo_dataset', 'target_tracker_model', 'weights', 'best.pt')
    print(f"New Weights Saved At: {best_weights}")
    print("==============================================\n")
    
if __name__ == '__main__':
    main()
