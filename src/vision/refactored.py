"""
TODO:
 - Implement ImageSource
 - Undistord found aruco in find_arucos
 - Implement set_cam_pos
"""

import numpy as np
import cv2
import pathlib
import warnings

# Lenghts are mesured in mm

def save_distortion_param(ref_images_path: str, saved_param_path: str):
    chessboard_shape = (9, 6)

    chessboard_inner_shape = chessboard_shape - np.array((1,1))

    # Load images and search for chessboard in them
    ref_images_floder = pathlib.Path(ref_images_path)
    image_res = None
    all_corners = []
    for im_file in ref_images_floder.iterdir():
        print(f"{im_file.name} found")
        # load ref image and converts it do grayscales
        im = cv2.imread(im_file)
        im = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)

        if image_res is None:
            image_res = np.shape(im)
        else:
            assert np.shape(im) == image_res,\
                "calibration images has differents resolution"

        #search for the chessboard in it
        print(f"processing {im_file.name}")
        # Je sais pas pourquoi il s'en fout du flag cv2.CALIB_CB_FAST_CHECK et c'est quand même long quand il trouve pas donc j'ai mis dans un dossier séparé
        success, corners = cv2.findChessboardCorners(im, chessboard_inner_shape)
        print(f"chessboard{"" if success else " not"} found")

        if success:
            all_corners.append(corners)
        else:
            warnings.warn(f"failed do find chessboard in {im_file.name}")
    assert len(all_corners) > 0,\
        "Cannot find any chessboard in the ref images."

    # Constuct theorical chessboard obj
    def make_chessboard_obj(shape: np.ndarray) -> np.ndarray:
        chessboard = np.zeros((3, *shape), dtype = np.float32).T
        chessboard[:, :, :2] = np.mgrid[0:shape[0], 0:shape[1]].T
        return chessboard.reshape((np.prod(shape), 3))
    chessboard_obj = make_chessboard_obj(chessboard_inner_shape)
    all_chessboard_obj = np.array([chessboard_obj for _ in all_corners])

    print(np.shape(all_corners[0]), np.shape(all_chessboard_obj[0]))

    success, cameraMatrix, distCoefs, t, r = cv2.calibrateCamera(all_chessboard_obj, all_corners, image_res, None, None)
    print(t)
    print(r)
    print(cameraMatrix)
    print(distCoefs)

    # Save param
    np.save(saved_param_path + "/cameraMatrix", cameraMatrix)
    np.save(saved_param_path + "/distCoefs", distCoefs)

def load_distortion_param(saved_param_path) -> tuple:
    cameraMatrix = np.load(saved_param_path + "/cameraMatrix.npy")
    distCoefs = np.load(saved_param_path + "/distCoefs.npy")
    return cameraMatrix, distCoefs

aruco_detector = None

def set_aruco_detector():
    global aruco_detector
    possibles_codes = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
    det_param = cv2.aruco.DetectorParameters()
    det_param.minMarkerPerimeterRate = 0.01
    det_param.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    aruco_detector = cv2.aruco.ArucoDetector(codesPossibles, detParam)

tags_found_in_source = {}
def find_arucos(source: ImageSource):
    global tags_found_in_source, aruco_detector
    im = source.get_next_img()

    # detect tags
    found_corners, ids, _ = aruco_detector.detectMarkers(im)

    # format found_corners
    new_corners_shape = (len(found_corners), 4, 2)
    found_corners = np.reshape(found_corners, new_corners_shape)

    # TODO: Undistord

    # format into a dict of list of tags found indexed by id
    tags_found_in_source = {}
    for corners, id in zip(found_corners, ids):
        if id in tags_found_in_source:
            tags_found_in_source[id].append(corners)
        else:
            tags_found_in_source[id] = [corners]

pos = None
rot = None
def set_cam_pos() -> bool:
    return success
