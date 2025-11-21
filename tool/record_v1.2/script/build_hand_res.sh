# apt-get install ffmpeg libsm6 libxext6  -y
# apt-get install -y python3-opencv
# pip3 install opencv-python
# pip3 install tdpm

root_path=${1}
fps=${2}
pic_encoding=${3}
glass_type=${4}

python3 $(pwd)/script/gennerate_hand_res_aisdk.py ${root_path} ${pic_encoding} ${glass_type}
status=$?

fr=30   
vs=480x640
# ffmpeg -r ${fr} -i ${root_path}/leftcam_res/res_%06d.jpg -c:v h264 -b:v 2500k -s ${vs} leftcam_out.mp4
# ffmpeg -r ${fr} -i ${root_path}/rightcam_res/res_%06d.jpg -c:v h264 -b:v 2500k -s ${vs} rightcam_out.mp4

root_path_res="${root_path}_template"


if [ $status -eq 0 ]; then
    echo "making output.mp4 ....................."
    if [ $glass_type = "bino" ]; then
        ffmpeg -i ${root_path_res}/leftcam_res/res_%010d.jpg -i ${root_path_res}/rightcam_res/res_%010d.jpg -filter_complex hstack -vsync vfr -q:v 2  ${root_path_res}/res_%010d.jpg
        ffmpeg -r ${fps} -f image2 -i ${root_path_res}/res_%010d.jpg -vcodec libx264 -crf 25 -pix_fmt yuv420p ${root_path_res}/output.mp4
    elif [ $glass_type = "mono" ]; then
        ffmpeg -r ${fps} -f image2 -i ${root_path_res}/leftcam_res/res_%010d.jpg -vcodec libx264 -crf 25 -pix_fmt yuv420p ${root_path_res}/output.mp4
    else
        echo "glass_type[{}] is not bino or mono, make output.mp4 failed"
    fi

    echo "making output.mp4 finished !!!!!!"
else
    echo "gennerate_hand_res_aisdk.py failed with status $status"
fi

