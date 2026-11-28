# wheels

Библиотеки Python для образа, скачанные заранее. Нужны на ПК, где Docker не может сам скачать их
с PyPI (ошибка `CERTIFICATE_VERIFY_FAILED` при сборке: корпоративный шлюз проверяет HTTPS, а его
корневого сертификата нет). Если папка пустая, сборка качает библиотеки с PyPI как обычно.

Скачать (на ПК с любым Python 3 и pip; проверка HTTPS включена). Одна команда, из папки проекта:

```powershell
python -m pip download --only-binary=:all: --platform manylinux2014_x86_64 --platform manylinux_2_28_x86_64 --python-version 3.12 --implementation cp --abi cp312 --abi abi3 --abi none -d wheels -r requirements.txt
```

Если на ПК стоит фильтр HTTPS антивируса (ESET), добавьте к команде `--cert certs\corp-ca.pem`
(как получить файл, см. `certs/README.md`).

После правки `requirements.txt` удалите старые `*.whl` и скачайте заново. Файлы `*.whl` в Git не попадают.
