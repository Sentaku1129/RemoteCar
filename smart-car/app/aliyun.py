import base64
import json

from alibabacloud_iot20180120.client import Client as Iot20180120Client
from alibabacloud_credentials.client import Client as CredentialClient
from alibabacloud_tea_openapi import models as open_api_models
from alibabacloud_iot20180120 import models as iot_20180120_models
from alibabacloud_tea_util import models as util_models
from alibabacloud_tea_util.client import Client as UtilClient

from app.config import settings
from app.logger import get_logger

logger = get_logger("iot")

class AliMQTT:
    def __init__(self):
        settings.validate()
        self.client = self.create_client(settings.ALI_ACCESS_KEY_ID, settings.ALI_ACCESS_KEY_SECRET)

    @staticmethod
    def create_client(access_key, access_secret, endpoint: str = None) -> Iot20180120Client:
        """创建并返回 IoT 客户端实例"""
        config = open_api_models.Config(
            type='access_key',
            access_key_id=access_key,
            access_key_secret=access_secret
        )

        credential = CredentialClient(config=config)

        config = open_api_models.Config(credential=credential)
        config.endpoint = endpoint or settings.ALI_IOT_ENDPOINT
        return Iot20180120Client(config)

    def register_dev(self, mac: str, iot_instance_id: str, product_key: str):
        """注册设备（MAC 作 DeviceName），返回云端下发的三元组"""
        register_device_request = iot_20180120_models.RegisterDeviceRequest(
            iot_instance_id=iot_instance_id,
            product_key=product_key,
            device_name=mac
        )
        runtime = util_models.RuntimeOptions()

        try:
            response = self.client.register_device_with_options(
                request=register_device_request,
                runtime=runtime
            ).to_map()
            logger.info("设备注册成功: %s", mac)
            logger.debug("注册响应: %s", response)
            if response['body']["Success"] is True:
                return response['body']["Data"]

        except Exception as e:
            logger.error("设备注册失败: %s, 错误: %s", mac, e)
            raise

    def delete_dev(self, iot_instance_id: str, product_key: str, device_name: str) -> bool:
        """删除云端设备，失败返回 False（不抛异常，调用方决定是否阻塞）"""
        request = iot_20180120_models.DeleteDeviceRequest(
            iot_instance_id=iot_instance_id,
            product_key=product_key,
            device_name=device_name
        )
        runtime = util_models.RuntimeOptions()

        try:
            response = self.client.delete_device_with_options(
                request=request,
                runtime=runtime
            ).to_map()
            logger.info("云端设备已删除: %s", device_name)
            return response.get('body', {}).get("Success") is True
        except Exception as e:
            # 云端设备不存在等场景会抛异常，放行以保证幂等
            logger.warning("设备云端删除失败: %s, 错误: %s", device_name, e)
            return False

    def query_device_status(self, iot_instance_id: str, product_key: str, device_name: str):
        """查询云端在线状态：ONLINE / OFFLINE，失败返回 None"""
        request = iot_20180120_models.QueryDeviceDetailRequest(
            iot_instance_id=iot_instance_id,
            product_key=product_key,
            device_name=device_name
        )
        runtime = util_models.RuntimeOptions()

        try:
            response = self.client.query_device_detail_with_options(
                request=request,
                runtime=runtime
            ).to_map()
            if response.get('body', {}).get("Success") is True:
                return response['body']["Data"].get("Status")
            return None
        except Exception as e:
            logger.warning("查询设备状态失败: %s, 错误: %s", device_name, e)
            return None

    def pub_to_device(self, iot_instance_id: str, product_key: str, device_name: str,
                      topic_short: str, payload: dict, qos: int = 1) -> dict:
        """经 Pub API 向设备自定义 topic 发消息（OTA 下发等），返回响应 body"""
        request = iot_20180120_models.PubRequest(
            iot_instance_id=iot_instance_id,
            product_key=product_key,
            topic_full_name=f"/{product_key}/{device_name}/user/{topic_short}",
            message_content=base64.b64encode(json.dumps(payload).encode()).decode(),
            qos=qos,
        )
        try:
            response = self.client.pub_with_options(
                request, util_models.RuntimeOptions()).to_map()
            body = response.get("body", {})
            if body.get("Success") is not True:
                logger.error("Pub 失败 %s/%s: %s", product_key, device_name,
                             body.get("ErrorMessage"))
            return body
        except Exception as e:
            logger.error("Pub 异常 %s/%s: %s", product_key, device_name, e)
            return {"Success": False, "ErrorMessage": str(e)}
