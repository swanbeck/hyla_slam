#!/usr/bin/env python3
"""Fetch the LiDAR scans of KITTI odometry sequence 00 from the public KITTI server.

Usage: python3 docker/fetch_kitti.py <folder> [number of scans]

Only the files of sequence 00 are read out of the 80 GB archive (HTTP range requests, about 8 GB for all 4541 scans).
Writes sequences/00/{velodyne/*.bin,calib.txt,times.txt} and poses/00.txt; files already present are kept, so the
command can be repeated after an interruption. KITTI is under CC BY-NC-SA 3.0, see https://www.cvlibs.net/datasets/kitti/.
"""
import io
import os
import sys
import time
import urllib.error
import urllib.request
import zipfile

SERVER = "https://s3.eu-central-1.amazonaws.com/avg-kitti/"


class RemoteFile(io.RawIOBase):
    """Read-only seekable file over HTTP range requests."""

    def __init__(self, url):
        super().__init__()
        self.url, self.position = url, 0
        request = urllib.request.Request(url, method="HEAD")
        with urllib.request.urlopen(request, timeout=60) as answer:  # nosec B310: fixed https server
            self.size = int(answer.headers["Content-Length"])

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.position

    def seek(self, offset, whence=io.SEEK_SET):
        base = {io.SEEK_SET: 0, io.SEEK_CUR: self.position, io.SEEK_END: self.size}[whence]
        self.position = base + offset
        return self.position

    def readinto(self, buffer):
        last = min(self.position + len(buffer), self.size) - 1
        if last < self.position:
            return 0
        for attempt in range(8):
            try:
                span = {"Range": f"bytes={self.position}-{last}"}
                request = urllib.request.Request(self.url, headers=span)
                with urllib.request.urlopen(request, timeout=60) as answer:  # nosec B310: fixed https server
                    data = answer.read()
                buffer[:len(data)] = data
                self.position += len(data)
                return len(data)
            except (urllib.error.URLError, OSError):
                time.sleep(2 ** attempt)
        raise OSError("no answer from " + self.url)


def remote_zip(path):
    return zipfile.ZipFile(io.BufferedReader(RemoteFile(SERVER + path), 1 << 20))


def save(archive, member, target):
    if os.path.exists(target):
        return
    with open(target + ".part", "wb") as stream:
        stream.write(archive.read(member))
    os.replace(target + ".part", target)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    root = sys.argv[1]
    count = int(sys.argv[2]) if len(sys.argv) > 2 else 4541
    sequence = os.path.join(root, "sequences", "00")
    os.makedirs(os.path.join(sequence, "velodyne"), exist_ok=True)
    os.makedirs(os.path.join(root, "poses"), exist_ok=True)
    with remote_zip("data_odometry_poses.zip") as archive:
        save(archive, "dataset/poses/00.txt", os.path.join(root, "poses", "00.txt"))
    with remote_zip("data_odometry_calib.zip") as archive:
        for name in ("calib.txt", "times.txt"):
            save(archive, "dataset/sequences/00/" + name, os.path.join(sequence, name))
    with remote_zip("data_odometry_velodyne.zip") as archive:
        for index in range(count):
            name = f"velodyne/{index:06d}.bin"
            save(archive, "dataset/sequences/00/" + name, os.path.join(sequence, name))
            if index % 100 == 0:
                print(f"{index}/{count}", flush=True)


if __name__ == "__main__":
    main()
