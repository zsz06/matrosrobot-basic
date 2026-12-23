import os
import base64
import time
from openai import OpenAI
from typing import Dict, List
from datetime import datetime

# ===================== 核心配置（根据实际情况调整） =====================
# 阿里云百炼API Key（优先从环境变量读取，Ubuntu下可执行 export DASHSCOPE_API_KEY="你的Key"）
API_KEY = os.getenv("DASHSCOPE_API_KEY", "sk-xxx")
# API端点（北京地域，新加坡地域替换为：https://dashscope-intl.aliyuncs.com/compatible-mode/v1）
BASE_URL = "https://dashscope.aliyuncs.com/compatible-mode/v1"
# 指定使用的模型版本
MODEL_NAME = "qwen3-vl-plus-2025-12-19"
# 支持的图片格式（Ubuntu下常见格式）
SUPPORTED_IMAGE_FORMATS = (".jpg", ".jpeg", ".png", ".bmp", ".webp")
# 目标文件夹（替换为你要评估的Ubuntu路径）
TARGET_FOLDER = "/home/zsz/matroscar_ws/src/matroscar_inspection_py/image"
# 是否开启思考过程（True=捕获模型推理过程，False=仅获取最终回复）
ENABLE_THINKING = True
# 思考过程最大Token数
THINKING_BUDGET = 81920
# API调用间隔（避免限流，RPM=60，建议≥1秒）
API_CALL_INTERVAL = 1
# 触发API调用的图片数量阈值（仅当图片数=5时执行）
REQUIRED_IMAGE_COUNT = 5

# ===================== 工具函数 =====================
def encode_local_image(image_path: str) -> str:
    """
    将Ubuntu本地图片转换为Base64编码（替代远程URL）
    :param image_path: 本地图片路径
    :return: Base64编码的图片URL（data:image/xxx;base64,...）
    """
    try:
        # 获取图片后缀，确定MIME类型
        ext = os.path.splitext(image_path)[1].lower().lstrip(".")
        if ext not in ["jpg", "jpeg", "png", "bmp", "webp"]:
            ext = "jpeg"  # 兜底默认类型
        mime_type = f"image/{ext}"

        # 读取并编码图片（Ubuntu下需确保文件有读取权限）
        with open(image_path, "rb") as f:
            image_bytes = f.read()
        base64_encoded = base64.b64encode(image_bytes).decode("utf-8")
        return f"data:{mime_type};base64,{base64_encoded}"
    except PermissionError:
        raise PermissionError(f"无读取权限：{image_path}，请执行 chmod 644 {image_path}")
    except FileNotFoundError:
        raise FileNotFoundError(f"图片文件不存在：{image_path}")
    except Exception as e:
        raise RuntimeError(f"图片编码失败 {image_path}：{str(e)}")

def get_all_images(folder_path: str) -> List[str]:
    """
    获取Ubuntu文件夹下所有支持的图片文件（过滤非图片/文件夹）
    :param folder_path: 目标文件夹路径
    :return: 图片文件绝对路径列表
    """
    if not os.path.isdir(folder_path):
        raise NotADirectoryError(f"文件夹不存在：{folder_path}")
    
    image_paths = []
    for filename in os.listdir(folder_path):
        file_path = os.path.abspath(os.path.join(folder_path, filename))
        # 过滤：是文件 + 后缀在支持列表中
        if os.path.isfile(file_path) and file_path.lower().endswith(SUPPORTED_IMAGE_FORMATS):
            image_paths.append(file_path)
    return image_paths

def analyze_image_safety(image_path: str, client: OpenAI) -> Dict[str, str]:
    """
    调用qwen3-vl-plus-2025-12-19模型评估图片场景安全性
    :param image_path: 本地图片路径
    :param client: OpenAI客户端实例
    :return: 包含思考过程、最终回复的字典
    """
    # 1. 编码本地图片
    image_base64_url = encode_local_image(image_path)
    
    # 2. 构造安全评估提示词（明确评估维度）
    user_prompt = """请作为专业的场景安全评估专家，分析以下图片的场景安全性，输出要求：
1. 场景描述：明确图片中的具体场景（如室内办公区、户外施工场地、家庭厨房等）；
2. 安全隐患：识别所有可见的安全风险（无隐患则注明“无明显安全隐患”）；
3. 安全等级：按“高安全/中等安全/低安全”评定；
4. 改进建议：针对隐患给出具体、可落地的改进措施（无隐患则无需建议）；
要求：语言简洁、条理清晰，总字数不超过300字。"""

    # 3. 构造请求消息
    messages = [
        {
            "role": "user",
            "content": [
                {
                    "type": "image_url",
                    "image_url": {"url": image_base64_url}
                },
                {"type": "text", "text": user_prompt}
            ]
        }
    ]

    # 4. 调用模型（流式输出，捕获思考过程+最终回复）
    reasoning_content = ""  # 模型思考过程
    answer_content = ""     # 模型最终回复
    is_answering = False    # 标记是否进入回复阶段

    try:
        completion = client.chat.completions.create(
            model=MODEL_NAME,
            messages=messages,
            stream=True,  # 流式输出
            extra_body={
                'enable_thinking': ENABLE_THINKING,
                "thinking_budget": THINKING_BUDGET
            },
            # 可选：返回Token使用量
            stream_options={"include_usage": True}
        )

        # 解析流式响应
        for chunk in completion:
            if not chunk.choices:
                # 打印Token使用量（可选）
                if hasattr(chunk, 'usage'):
                    print(f"Token使用量：输入{chunk.usage.prompt_tokens}，输出{chunk.usage.completion_tokens}")
                continue

            delta = chunk.choices[0].delta
            # 捕获思考过程
            if hasattr(delta, 'reasoning_content') and delta.reasoning_content:
                reasoning_content += delta.reasoning_content
            # 捕获最终回复
            if delta.content:
                if not is_answering:
                    is_answering = True
                answer_content += delta.content

        return {
            "image_path": image_path,
            "thinking_process": reasoning_content.strip() if ENABLE_THINKING else "未开启思考过程",
            "safety_evaluation": answer_content.strip() or "模型未返回有效评估结果"
        }
    except Exception as e:
        error_msg = f"评估失败：{str(e)}"
        print(f"{image_path} -> {error_msg}")
        return {
            "image_path": image_path,
            "thinking_process": error_msg,
            "safety_evaluation": error_msg
        }

def generate_evaluation_report(folder_path: str, evaluation_results: List[Dict[str, str]]) -> None:
    """
    在目标文件夹生成Markdown格式的评估报告（Ubuntu下兼容UTF-8编码）
    :param folder_path: 报告保存路径（与图片同文件夹）
    :param evaluation_results: 所有图片的评估结果列表
    """
    # 报告文件名（带时间戳，避免覆盖）
    report_filename = f"场景安全评估报告_{datetime.now().strftime('%Y%m%d_%H%M%S')}.md"
    report_path = os.path.join(folder_path, report_filename)

    # 构造报告内容（拆分字符串，避免引号嵌套冲突）
    report_content = f"""# 图片场景安全评估报告
生成时间：{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}
评估文件夹：{folder_path}
评估图片总数：{len(evaluation_results)}
使用模型：{MODEL_NAME}

---

## 评估结果汇总
| 序号 | 图片文件 | 安全等级（摘要） |
|------|----------|------------------|
"""

    # 生成汇总表格
    for idx, result in enumerate(evaluation_results, 1):
        # 提取安全等级（从评估结果中简化）
        safety_level = "未知"
        eval_text = result["safety_evaluation"]
        if "高安全" in eval_text:
            safety_level = "高安全"
        elif "中等安全" in eval_text:
            safety_level = "中等安全"
        elif "低安全" in eval_text:
            safety_level = "低安全"
        
        report_content += f"| {idx} | {os.path.basename(result['image_path'])} | {safety_level} |\n"

    report_content += "\n---\n## 详细评估结果\n"

    # 生成详细评估（含思考过程）- 修复引号嵌套问题
    for idx, result in enumerate(evaluation_results, 1):
        # 拆分字符串拼接，避免f-string嵌套三重引号
        detail_header = f"### 图片 {idx}：{os.path.basename(result['image_path'])}\n"
        detail_path = f"**文件路径**：{result['image_path']}\n\n"
        detail_thinking = f"#### 模型思考过程\n```\n{result['thinking_process']}\n```\n\n"
        detail_evaluation = f"#### 安全评估结果\n{result['safety_evaluation']}\n\n---\n\n"
        
        # 拼接当前图片的详细内容
        report_content += detail_header + detail_path + detail_thinking + detail_evaluation

    # 写入报告（Ubuntu下确保UTF-8编码，避免中文乱码）
    try:
        with open(report_path, "w", encoding="utf-8") as f:
            f.write(report_content)
        print(f"\n✅ 评估报告已生成：{report_path}")
    except PermissionError:
        raise PermissionError(f"❌ 无写入权限：{folder_path}，请执行 chmod 755 {folder_path}")
    except Exception as e:
        raise RuntimeError(f"❌ 生成报告失败：{str(e)}")

# ===================== 主执行函数 =====================
def main():
    # 1. 初始化OpenAI客户端（仅做初始化，未调用API）
    try:
        client = OpenAI(
            api_key=API_KEY,
            base_url=BASE_URL
        )
        print("✅ 客户端初始化成功")
    except Exception as e:
        print(f"❌ 客户端初始化失败：{str(e)}")
        return

    # 2. 获取目标文件夹中的图片
    try:
        image_paths = get_all_images(TARGET_FOLDER)
        current_image_count = len(image_paths)
        print(f"✅ 检测到目标文件夹中有 {current_image_count} 张支持的图片")
        
        # 核心判断：仅当图片数量=5时，才继续调用API
        if current_image_count != REQUIRED_IMAGE_COUNT:
            print(f"⚠️ 仅当文件夹内图片数量为 {REQUIRED_IMAGE_COUNT} 张时才会调用API生成报告，当前数量为 {current_image_count} 张，终止流程")
            return  # 直接终止，不调用API
        
        print(f"✅ 图片数量符合要求（{REQUIRED_IMAGE_COUNT}张），开始评估流程")
    except Exception as e:
        print(f"❌ 读取图片失败：{str(e)}")
        return

    # 3. 逐张评估图片（带限流）
    evaluation_results = []
    for idx, image_path in enumerate(image_paths, 1):
        print(f"\n正在评估 [{idx}/{len(image_paths)}]：{os.path.basename(image_path)}")
        result = analyze_image_safety(image_path, client)
        evaluation_results.append(result)
        # 限流：避免超过RPM=60的限制
        time.sleep(API_CALL_INTERVAL)

    # 4. 生成评估报告
    try:
        generate_evaluation_report(TARGET_FOLDER, evaluation_results)
    except Exception as e:
        print(f"❌ 生成报告失败：{str(e)}")

# ===================== 执行入口 =====================
if __name__ == "__main__":
    # Ubuntu下直接执行该脚本
    main()