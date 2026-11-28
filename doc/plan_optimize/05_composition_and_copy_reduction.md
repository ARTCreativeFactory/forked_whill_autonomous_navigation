# 改善単位05: Componentsとコピー削減

## 1. 目的

C++化した高帯域ノードをComposableNodeContainerへ収容し、対応可能な通信でintra-processを利用して、シリアライズ、DDS転送およびメッセージコピーを減らす。

## 2. 適用順序

本改善はOuster/URG C++版の受入後に行う。Pythonノードを無理に同居させず、単独プロセス版を先に性能基準とする。

候補は次の順で評価する。

1. C++センサーフィルタ同士または直接のC++購読者
2. Nav2のcomponent対応ノード
3. その他の低帯域ノード

## 3. 外部仕様

コンテナ化後も、外部プロセスから同じtopic名、型、QoSで購読できなければならない。intra-process専用にして外部購読を失わせない。node名、namespace、parameter file、lifecycle順序、remapを維持する。

## 4. 設計

- 単独実行可能なcomponent libraryとstandalone executableの双方を提供する。
- `use_intra_process_comms`はlaunch引数で切替可能にする。
- PointCloud2 publisherでは可能ならunique ownershipのpublish経路を用いる。
- lifecycle nodeのconfigure/activate順序を現在のlifecycle managerと同一にする。
- 障害時の影響範囲拡大を考慮し、安全監視ノードとdriverを同じcontainerへ入れない。
- MultiThreadedExecutor導入は処理順を変えるため、本改善とは分離する。初期評価はSingleThreadedExecutorで行う。

## 5. 試験

- standalone、component、component＋intra-processの3構成で外部契約試験を実施する。
- 外部subscriberと同一container subscriberを同時に接続する。
- lifecycle遷移、再起動、component unload時の挙動を確認する。
- 1ノードの例外や停止がcontainer全体へ与える影響を確認する。

## 6. 性能評価

CPUだけでなく、DDS送受信バイト、publisherからsubscriberまでのレイテンシ、コピー回数、container全体RSSを測る。PointCloud2が実際には外部プロセスのCostmapへ渡る構成なら、intra-processの効果がないことを明記する。

## 7. 採用条件

外部購読互換と障害分離要件を満たし、対象経路のコピーまたはレイテンシが測定可能な範囲で減ること。効果が小さく運用・デバッグが複雑になる場合は採用しない。

