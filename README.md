# bulldog_drv

AKB-PCR20XをLinuxで動かそうとしたもの。Claude Code (Sonnet 4.6) で作成。

地上波とその他細かい動作は未確認。

recisdbで`/dev/bulldogvideo0`を指定してください。

## 使用

### インストール

```
make install-etc
cp -a . /usr/src/bulldog-1.0.0
dkms add -m bulldog -v 1.0.0
dkms install -m bulldog -v 1.0.0
```

### アンインストール

```
dkms remove -m bulldog -v 1.0.0 --all
rm -rf /usr/src/bulldog-1.0.0
make uninstall-etc
```

## 動作確認環境

- Debian 13 x86_64

## 参考

- https://github.com/hyrolean/BonFx2
- https://github.com/tsukumijima/px4_drv
- https://github.com/kazuki0824/recisdb-rs
